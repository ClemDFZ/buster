"""Probe presence of ESP serial and CSI (MJPEG or Argus)."""
from __future__ import annotations

import glob
import os
import socket
import subprocess
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import List, Optional
from urllib.parse import urlparse


@dataclass
class ProbeResult:
    name: str
    present: bool
    detail: str


# Same USB roles as tank_base.hw_probe. Keep the id tables in sync.
_MEGA_IDS = {
    ("2341", "0010"),
    ("2341", "003f"),
    ("2341", "0042"),
    ("2341", "0044"),
    ("2a03", "0010"),
    ("2a03", "003f"),
    ("2a03", "0042"),
    ("2a03", "0044"),
}
_ESP_IDS = {
    ("10c4", "ea60"),
    ("10c4", "ea70"),
    ("10c4", "ea71"),
    ("1a86", "7523"),
    ("1a86", "7522"),
    ("1a86", "55d4"),
    ("1a86", "5523"),
    ("303a", "1001"),
    ("303a", "0002"),
    ("303a", "1002"),
    ("303a", "0009"),
}


def list_serial_ports() -> List[str]:
    """Prefer ttyUSB* (CP2102 ESP32) then ttyACM*."""
    return sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))


def _read_sysfs(path: str) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return handle.read().strip()
    except OSError:
        return ""


def _by_id_links(port: str) -> List[str]:
    real = os.path.realpath(port)
    root = "/dev/serial/by-id"
    if not os.path.isdir(root):
        return []
    found: List[str] = []
    for name in sorted(os.listdir(root)):
        link = os.path.join(root, name)
        try:
            if os.path.realpath(link) == real:
                found.append(link)
        except OSError:
            continue
    return found


def usb_identity(port: str) -> tuple[str, str, str]:
    """Return (vid, pid, text) lowercase. Reads sysfs only; does not open the tty."""
    vid = pid = ""
    manufacturer = product = ""
    name = os.path.basename(os.path.realpath(port))
    cur = f"/sys/class/tty/{name}/device"
    if os.path.exists(cur):
        cur = os.path.realpath(cur)
        for _ in range(8):
            vendor = _read_sysfs(os.path.join(cur, "idVendor")).lower()
            product_id = _read_sysfs(os.path.join(cur, "idProduct")).lower()
            if len(vendor) == 4 and len(product_id) == 4:
                vid, pid = vendor, product_id
                manufacturer = _read_sysfs(os.path.join(cur, "manufacturer"))
                product = _read_sysfs(os.path.join(cur, "product"))
                break
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    by_id = " ".join(os.path.basename(link) for link in _by_id_links(port))
    text = " ".join(part.lower() for part in (manufacturer, product, by_id) if part)
    return vid, pid, text


def device_role(vid: str, pid: str, text: str = "") -> str:
    """Classify a USB serial identity: 'mega', 'esp', or ''."""
    vid = (vid or "").lower()
    pid = (pid or "").lower()
    text = (text or "").lower()
    if (vid, pid) in _MEGA_IDS or (vid in ("2341", "2a03") and "mega" in text):
        return "mega"
    if "arduino" in text and "mega" in text:
        return "mega"
    if vid == "303a" or (vid, pid) in _ESP_IDS:
        return "esp"
    if any(mark in text for mark in ("esp32", "espressif", "cp210", "ch340", "ch910")):
        return "esp"
    return ""


def port_role(port: str) -> str:
    vid, pid, text = usb_identity(port)
    return device_role(vid, pid, text)


def is_mega_port(port: str) -> bool:
    return port_role(port) == "mega"


def describe_port(port: str) -> str:
    vid, pid, _text = usb_identity(port)
    role = port_role(port) or "other"
    ids = f"{vid}:{pid}" if vid else "no-id"
    return f"{port} ({ids} {role})"


def describe_serial_ports() -> str:
    ports = list_serial_ports()
    if not ports:
        return "none"
    return ", ".join(describe_port(port) for port in ports)


def _stable_path(port: str) -> str:
    links = _by_id_links(port)
    return links[0] if links else port


def list_esp_ports() -> List[str]:
    return [port for port in list_serial_ports() if port_role(port) == "esp"]


def resolve_esp_port(preferred: str = "auto") -> Optional[str]:
    """ESP32 only. `auto` never opens the Arduino Mega port."""
    if preferred and preferred != "auto":
        if not os.path.exists(preferred):
            return None
        role = port_role(preferred)
        if role == "esp":
            return preferred
        if role == "":
            return preferred
        return None
    for port in list_serial_ports():
        if port_role(port) == "esp":
            return _stable_path(port)
    return None


def probe_esp(preferred: str = "auto") -> ProbeResult:
    chosen = resolve_esp_port(preferred)
    if chosen:
        detail = describe_port(chosen)
        if preferred == "auto":
            detail = f"auto → {detail}"
        return ProbeResult("esp", True, detail)
    if preferred and preferred != "auto":
        if not os.path.exists(preferred):
            return ProbeResult("esp", False, f"{preferred} missing; seen {describe_serial_ports()}")
        return ProbeResult("esp", False, f"{describe_port(preferred)} is not an ESP32")
    ports = list_serial_ports()
    if ports:
        return ProbeResult("esp", False, f"no ESP32; skipped {describe_serial_ports()}")
    return ProbeResult("esp", False, "no ttyUSB/ttyACM found")


def probe_mjpeg(url: str, timeout_s: float = 1.5) -> ProbeResult:
    try:
        req = urllib.request.Request(url, method="GET")
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            code = getattr(resp, "status", 200)
            _ = resp.read(64)
            return ProbeResult("csi_mjpeg", True, f"HTTP {code} {url}")
    except Exception as exc:
        try:
            u = urlparse(url)
            host = u.hostname or "127.0.0.1"
            port = u.port or 80
            with socket.create_connection((host, port), timeout=timeout_s):
                return ProbeResult("csi_mjpeg", False, f"port {host}:{port} open but GET failed: {exc}")
        except Exception:
            return ProbeResult("csi_mjpeg", False, f"unreachable {url} ({exc})")


def probe_argus() -> ProbeResult:
    videos = sorted(glob.glob("/dev/video*"))
    has_gst = False
    try:
        out = subprocess.run(
            ["gst-inspect-1.0", "nvarguscamerasrc"],
            check=False,
            capture_output=True,
            text=True,
            timeout=3.0,
        )
        has_gst = out.returncode == 0
    except (FileNotFoundError, subprocess.SubprocessError):
        has_gst = False
    if videos and has_gst:
        return ProbeResult("csi_argus", True, f"nvarguscamerasrc + {', '.join(videos[:4])}")
    if has_gst:
        return ProbeResult("csi_argus", False, "nvarguscamerasrc present but no /dev/video*")
    if videos:
        return ProbeResult("csi_argus", False, "/dev/video* present but nvarguscamerasrc missing")
    return ProbeResult("csi_argus", False, "no Argus/CSI video device")


def probe_all(
    serial_port: str = "auto",
    mjpeg_url: str = "http://127.0.0.1:5003/video_feed/color",
    csi_owner: str = "pantilt",
) -> List[ProbeResult]:
    results = [probe_esp(serial_port)]
    if csi_owner == "ros":
        results.append(probe_argus())
    else:
        results.append(probe_mjpeg(mjpeg_url))
    return results


def format_probe_report(results: List[ProbeResult]) -> str:
    lines = ["[tank_pantilt] hardware probe:"]
    for r in results:
        mark = "OK " if r.present else "MISS"
        lines.append(f"  [{mark}] {r.name}: {r.detail}")
    return "\n".join(lines)


def want_enabled(flag: str, present: bool) -> bool:
    """flag: auto|true|false → whether to start component."""
    v = flag.strip().lower()
    if v in ("false", "0", "no", "off"):
        return False
    if v in ("true", "1", "yes", "on"):
        return True
    return present
