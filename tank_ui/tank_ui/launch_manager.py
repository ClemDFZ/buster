"""Spawn / stop ros2 launch stacks with process-group signalling."""
from __future__ import annotations

import os
import re
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Set


LOG_DIR = Path("/tmp/tank_ui")
READY_TIMEOUT_S = 12.0
# SIGINT/SIGTERM from our Stop button — not a crash.
_STOP_CODES = {0, -signal.SIGINT, -signal.SIGTERM, 128 + signal.SIGINT, 128 + signal.SIGTERM}

_HARD_FAIL = re.compile(
    r"Traceback \(most recent call last\)"
    r"|Package '[^']+' not found"
    r"|executable .+ not found"
    r"|failed to start process"
    r"|\[FATAL\]",
    re.I,
)
_DIED = re.compile(r"\[([A-Za-z0-9_]+)-\d+\]: process has died", re.I)


@dataclass
class StackDef:
    name: str
    label: str
    category: str
    cmd: List[str]
    nodes_required: List[str] = field(default_factory=list)
    nodes_optional: List[str] = field(default_factory=list)
    conflicts: List[str] = field(default_factory=list)
    topics_required: List[str] = field(default_factory=list)


@dataclass
class StackRuntime:
    proc: Optional[subprocess.Popen] = None
    log_path: Optional[Path] = None
    started_at: float = 0.0
    last_error: str = ""
    exit_code: Optional[int] = None
    crashed: bool = False
    stop_requested: bool = False
    log_off: int = 0
    ever_started: bool = False
    pgid: Optional[int] = None


def parse_stacks(raw: Any) -> Dict[str, StackDef]:
    """Parse ros parameter dict (or nested yaml) into StackDef map."""
    out: Dict[str, StackDef] = {}
    if not isinstance(raw, dict):
        return out
    for name, cfg in raw.items():
        if not isinstance(cfg, dict):
            continue
        cmd = cfg.get("cmd") or []
        if isinstance(cmd, str):
            cmd = cmd.split()
        out[str(name)] = StackDef(
            name=str(name),
            label=str(cfg.get("label") or name),
            category=str(cfg.get("category") or name),
            cmd=[str(c) for c in cmd],
            nodes_required=[str(n) for n in (cfg.get("nodes_required") or [])],
            nodes_optional=[str(n) for n in (cfg.get("nodes_optional") or [])],
            conflicts=[str(n) for n in (cfg.get("conflicts") or [])],
            topics_required=[str(t) for t in (cfg.get("topics_required") or [])],
        )
    return out


class LaunchManager:
    def __init__(self, stacks: Dict[str, StackDef]) -> None:
        self._stacks = stacks
        self._rt: Dict[str, StackRuntime] = {k: StackRuntime() for k in stacks}
        self._lock = threading.Lock()
        LOG_DIR.mkdir(parents=True, exist_ok=True)

    def list_defs(self) -> Dict[str, StackDef]:
        return self._stacks

    def start(self, name: str, env: Optional[dict] = None, extra_args: Optional[List[str]] = None) -> dict:
        if name not in self._stacks:
            return {"ok": False, "message": f"unknown stack '{name}'"}
        if self.process_alive(name):
            return {"ok": True, "message": "already running"}
        sd = self._stacks[name]
        if not sd.cmd:
            return {"ok": False, "message": "empty cmd"}
        stopped: List[str] = []
        for other in sd.conflicts:
            if other == name or other not in self._stacks:
                continue
            was_alive = self.process_alive(other)
            self.stop(other)
            if was_alive:
                stopped.append(other)
        with self._lock:
            rt = self._rt[name]
            if rt.proc is not None and rt.proc.poll() is None:
                return {"ok": True, "message": "already running"}
            cmd = list(sd.cmd)
            if extra_args:
                cmd.extend(str(item) for item in extra_args)
            log_path = LOG_DIR / f"{name}.log"
            try:
                log_f = open(log_path, "ab", buffering=0)
                log_f.write(
                    f"\n===== start {time.strftime('%Y-%m-%d %H:%M:%S')} "
                    f"{' '.join(sd.cmd)} =====\n".encode()
                )
            except OSError as exc:
                return {"ok": False, "message": f"log open failed: {exc}"}
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdout=log_f,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                    env=env or os.environ.copy(),
                )
            except OSError as exc:
                log_f.close()
                rt.last_error = str(exc)
                rt.crashed = True
                return {"ok": False, "message": str(exc)}
            rt.proc = proc
            rt.log_path = log_path
            try:
                rt.pgid = os.getpgid(proc.pid)
            except OSError:
                rt.pgid = proc.pid
            rt.started_at = time.monotonic()
            rt.last_error = ""
            rt.exit_code = None
            rt.crashed = False
            rt.stop_requested = False
            rt.ever_started = True
            try:
                rt.log_off = log_path.stat().st_size
            except OSError:
                rt.log_off = 0
            message = f"started pid={proc.pid}"
            if stopped:
                message += " (stopped " + ", ".join(stopped) + ")"
            return {
                "ok": True,
                "message": message,
                "pid": proc.pid,
                "stopped": stopped,
            }

    def _node_pids(self, sd: StackDef) -> List[int]:
        """PIDs whose cmdline contains __node:=<required|optional> (orphans after launch dies)."""
        needles = [f"__node:={n.lstrip('/')}" for n in (sd.nodes_required + sd.nodes_optional)]
        if not needles:
            return []
        found: List[int] = []
        try:
            ents = list(Path("/proc").iterdir())
        except OSError:
            return []
        for entry in ents:
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            try:
                cmd = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode(
                    "utf-8", "replace"
                )
            except OSError:
                continue
            if any(n in cmd for n in needles):
                found.append(pid)
        return found

    def _signal_pids(self, pids: List[int], sig: int) -> None:
        for pid in pids:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError, OSError):
                continue

    def _live_pgids(self, except_name: Optional[str] = None) -> Set[int]:
        """Process groups of stacks this manager still has running."""
        found: Set[int] = set()
        for name, rt in self._rt.items():
            if name == except_name or rt.proc is None or rt.proc.poll() is not None:
                continue
            if rt.pgid:
                found.add(rt.pgid)
                continue
            try:
                found.add(os.getpgid(rt.proc.pid))
            except OSError:
                continue
        return found

    def _owned_pids(self, sd: StackDef, pgid: Optional[int]) -> List[int]:
        """Node processes that belong to this stack's launch, not to another live stack.

        Record's optional nodes share names with base and pantilt (mega_bridge,
        pantilt_bridge). Reaping by name alone kills the stack that is already up.
        """
        protected = self._live_pgids(sd.name)
        if pgid is None:
            # No launch of our own: never signal nodes that another stack already started.
            return []
        protected.discard(pgid)
        owned: List[int] = []
        for pid in self._node_pids(sd):
            try:
                group = os.getpgid(pid)
            except OSError:
                continue
            if group == pgid and group not in protected:
                owned.append(pid)
        return owned

    def _reap_nodes(self, sd: StackDef, pgid: Optional[int] = None, timeout_s: float = 6.0) -> None:
        """SIGINT → SIGTERM → SIGKILL leftover node processes (venv python ignores launch death)."""
        pids = self._owned_pids(sd, pgid)
        if not pids:
            return
        self._signal_pids(pids, signal.SIGINT)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            pids = self._owned_pids(sd, pgid)
            if not pids:
                return
            time.sleep(0.15)
        self._signal_pids(pids, signal.SIGTERM)
        time.sleep(0.4)
        pids = self._owned_pids(sd, pgid)
        if pids:
            self._signal_pids(pids, signal.SIGKILL)

    def stop(self, name: str, timeout_s: float = 8.0) -> dict:
        with self._lock:
            if name not in self._stacks:
                return {"ok": False, "message": f"unknown stack '{name}'"}
            sd = self._stacks[name]
            rt = self._rt[name]
            rt.stop_requested = True
            proc = rt.proc
            pgid = rt.pgid
            if proc is not None and proc.poll() is not None:
                rt.exit_code = proc.returncode
                rt.proc = None
                proc = None

        if proc is not None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            except OSError as exc:
                return {"ok": False, "message": str(exc)}

            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    break
                time.sleep(0.1)

            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except (ProcessLookupError, OSError):
                    pass
                try:
                    proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except (ProcessLookupError, OSError):
                        pass

        self._reap_nodes(sd, pgid)

        with self._lock:
            rt = self._rt[name]
            if rt.proc is not None:
                rt.exit_code = rt.proc.poll()
            rt.proc = None
            rt.pgid = None
        return {"ok": True, "message": "stopped"}

    def _log_hint(self, path: Optional[Path], off: int = 0) -> str:
        if path is None or not path.is_file():
            return ""
        try:
            data = path.read_bytes()
        except OSError:
            return ""
        text = data[max(0, off) :].decode("utf-8", errors="replace")
        hits = [
            ln.strip()
            for ln in text.splitlines()
            if _HARD_FAIL.search(ln) or "process has died" in ln.lower()
        ]
        if hits:
            return hits[-1][:400]
        tail = [ln.strip() for ln in text.splitlines() if ln.strip()]
        if not tail:
            return ""
        return " | ".join(tail[-3:])[:400]

    def _scan_log(self, sd: StackDef, rt: StackRuntime) -> None:
        if rt.log_path is None or not rt.log_path.is_file():
            return
        try:
            size = rt.log_path.stat().st_size
        except OSError:
            return
        if size <= rt.log_off:
            return
        try:
            data = rt.log_path.read_bytes()[rt.log_off : size]
        except OSError:
            return
        rt.log_off = size
        text = data.decode("utf-8", errors="replace")
        optional = {n.lstrip("/") for n in sd.nodes_optional}
        for ln in text.splitlines():
            died = _DIED.search(ln)
            if died:
                node = died.group(1)
                if node in optional:
                    continue
                rt.crashed = True
                rt.last_error = ln.strip()[:400]
                continue
            if "process has died" in ln.lower():
                rt.crashed = True
                rt.last_error = ln.strip()[:400]
                continue
            if _HARD_FAIL.search(ln):
                rt.crashed = True
                rt.last_error = ln.strip()[:400]

    def _reap_proc(self, name: str) -> bool:
        """True if launch process still running. Records unexpected exit as crash."""
        rt = self._rt[name]
        if rt.proc is None:
            return False
        rc = rt.proc.poll()
        if rc is None:
            return True
        rt.exit_code = rc
        rt.proc = None
        if rt.stop_requested:
            return False
        rt.crashed = True
        hint = self._log_hint(rt.log_path, 0)
        if rc not in _STOP_CODES:
            rt.last_error = hint or f"launch exited rc={rc}"
        else:
            rt.last_error = hint or rt.last_error or f"launch exited rc={rc}"
        return False

    def process_alive(self, name: str) -> bool:
        with self._lock:
            if name not in self._rt:
                return False
            return self._reap_proc(name)

    def status(
        self,
        name: str,
        live_nodes: set,
        live_topics: Optional[Set[str]] = None,
    ) -> dict:
        """Return stack status dict with color: red|orange|green."""
        sd = self._stacks[name]
        live_topics = live_topics or set()
        with self._lock:
            rt = self._rt[name]
            alive = self._reap_proc(name)
            self._scan_log(sd, rt)

        required = [n.lstrip("/") for n in sd.nodes_required]
        optional = [n.lstrip("/") for n in sd.nodes_optional]
        present_req = [n for n in required if n in live_nodes]
        present_opt = [n for n in optional if n in live_nodes]
        missing_req = [n for n in required if n not in live_nodes]
        missing_topics = [t for t in sd.topics_required if t not in live_topics]
        all_req_up = not missing_req and not missing_topics
        age = time.monotonic() - rt.started_at if rt.started_at else 0.0
        timed_out = alive and rt.ever_started and age >= READY_TIMEOUT_S and not all_req_up

        if timed_out:
            with self._lock:
                rt.crashed = True
                bits = []
                if missing_req:
                    bits.append("nodes " + ",".join(missing_req))
                if missing_topics:
                    bits.append("topics " + ",".join(missing_topics))
                rt.last_error = rt.last_error or ("timeout: missing " + " ; ".join(bits))

        crashed = rt.crashed
        if crashed:
            color = "red"
        elif not alive:
            color = "red"
        elif not all_req_up:
            color = "orange"
        else:
            color = "green"

        with self._lock:
            pid = rt.proc.pid if rt.proc is not None and rt.proc.poll() is None else None
            err = rt.last_error
            log_path = str(rt.log_path) if rt.log_path else ""
            exit_code = rt.exit_code

        return {
            "name": name,
            "label": sd.label,
            "category": sd.category,
            "color": color,
            "process_alive": alive,
            "crashed": crashed,
            "pid": pid,
            "exit_code": exit_code,
            "nodes_required": required,
            "nodes_optional": optional,
            "nodes_present": present_req + present_opt,
            "nodes_missing": missing_req,
            "topics_required": list(sd.topics_required),
            "topics_missing": missing_topics,
            "log_path": log_path,
            "last_error": err,
            "cmd": sd.cmd,
        }

    def statuses(self, live_nodes: set, live_topics: Optional[Set[str]] = None) -> List[dict]:
        return [self.status(n, live_nodes, live_topics) for n in self._stacks]

    def tail_log(self, name: str, n: int = 200) -> dict:
        with self._lock:
            rt = self._rt.get(name)
            path = rt.log_path if rt else None
        if path is None or not path.is_file():
            fallback = LOG_DIR / f"{name}.log"
            path = fallback if fallback.is_file() else None
        if path is None:
            return {"ok": False, "message": "no log", "lines": []}
        try:
            data = path.read_bytes()
        except OSError as exc:
            return {"ok": False, "message": str(exc), "lines": []}
        text = data.decode("utf-8", errors="replace")
        lines = text.splitlines()
        return {"ok": True, "lines": lines[-max(1, n) :], "path": str(path)}
