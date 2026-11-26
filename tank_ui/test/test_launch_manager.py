"""LaunchManager exclusive stacks. No ROS."""
import os
from pathlib import Path

import yaml

import tank_ui.launch_manager as lm
from tank_ui.launch_manager import LaunchManager, parse_stacks


def _manager(tmp_path, monkeypatch):
    monkeypatch.setattr(lm, "LOG_DIR", tmp_path)
    raw = {
        "base": {
            "label": "Base",
            "category": "base",
            "cmd": ["echo", "base"],
            "nodes_required": ["zz_mega_not_real"],
            "conflicts": ["record"],
        },
        "record": {
            "label": "Record",
            "category": "record",
            "cmd": ["echo", "record"],
            "nodes_required": ["zz_record_not_real"],
            "conflicts": ["base"],
            "extra_ignored": True,
        },
    }
    manager = LaunchManager(parse_stacks(raw))
    monkeypatch.setattr(manager, "_reap_nodes", lambda *_a, **_k: None)
    return manager


class _Proc:
    def __init__(self, pid):
        self.pid = pid
        self.returncode = None
        self._dead = False

    def poll(self):
        return 0 if self._dead else None

    def wait(self, timeout=None):
        self._dead = True
        self.returncode = 0
        return 0


def test_record_stops_running_base(tmp_path, monkeypatch):
    manager = _manager(tmp_path, monkeypatch)
    procs = []

    def fake_popen(cmd, **_kwargs):
        proc = _Proc(41000 + len(procs))
        procs.append((cmd, proc))
        return proc

    def fake_killpg(pid, _sig):
        for _cmd, proc in procs:
            if proc.pid == pid:
                proc._dead = True

    monkeypatch.setattr(lm.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(os, "killpg", fake_killpg)

    first = manager.start("base")
    assert first["ok"] is True
    assert first["stopped"] == []
    second = manager.start("record", extra_args=["label:=loop"])
    assert second["stopped"] == ["base"]
    assert "stopped base" in second["message"]
    assert not manager.process_alive("base")
    assert manager.process_alive("record")
    assert procs[1][0][:2] == ["echo", "record"]
    assert "label:=loop" in procs[1][0]


def test_stacks_yaml_record_conflicts():
    path = Path(__file__).resolve().parents[1] / "config" / "stacks.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    stacks = parse_stacks(data["stacks"])
    assert stacks["record"].conflicts == ["base", "pantilt"]
    assert "record" in stacks["base"].conflicts
    assert "record" in stacks["pantilt"].conflicts
    assert stacks["record"].cmd[2:4] == ["tank_record", "record.launch.py"]
