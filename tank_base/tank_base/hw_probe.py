"""Probe presence of Mega serial and RealSense USB."""
from __future__ import annotations

import glob
import os
import subprocess
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class ProbeResult:
    name: str
    present: bool
    detail: str


# Arduino Mega 2560 CDC. This robot: 2a03:0042 (Arduino Srl Mega 2560 Rev3).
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
# ESP32 USB-UART. This robot: 10c4:ea60 (CP2102 on the pantilt ESP32).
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
    return sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))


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


def resolve_mega_port(preferred: str = "auto") -> Optional[str]:
    """Arduino Mega only. `auto` never opens the ESP32 port."""
    if preferred and preferred != "auto":
        if not os.path.exists(preferred):
            return None
        role = port_role(preferred)
        if role == "mega":
            return preferred
        if role == "":
            return preferred
        return None
    for port in list_serial_ports():
        if port_role(port) == "mega":
            return _stable_path(port)
    return None


def probe_mega(preferred: str = "auto") -> ProbeResult:
    chosen = resolve_mega_port(preferred)
    if chosen:
        detail = describe_port(chosen)
        if preferred == "auto":
            detail = f"auto → {detail}"
        return ProbeResult("mega", True, detail)
    if preferred and preferred != "auto":
        if not os.path.exists(preferred):
            return ProbeResult("mega", False, f"{preferred} missing; seen {describe_serial_ports()}")
        return ProbeResult("mega", False, f"{describe_port(preferred)} is not an Arduino Mega")
    ports = list_serial_ports()
    if ports:
        return ProbeResult("mega", False, f"no Arduino Mega; skipped {describe_serial_ports()}")
    return ProbeResult("mega", False, "no ttyACM/ttyUSB found")


def _lsusb_text() -> str:
    try:
        out = subprocess.run(
            ["lsusb"],
            check=False,
            capture_output=True,
            text=True,
            timeout=3.0,
        )
        return (out.stdout or "") + (out.stderr or "")
    except (FileNotFoundError, subprocess.SubprocessError):
        return ""


def probe_realsense() -> ProbeResult:
    text = _lsusb_text().lower()
    # Common Intel RealSense USB ids / names
    keys = ("realsense", "intel corp", "8086:0b", "8086:0a", "8086:0ad", "depth camera")
    if any(k in text for k in keys):
        hit = next((ln.strip() for ln in text.splitlines() if "realsense" in ln or "8086:0" in ln), "usb match")
        return ProbeResult("realsense", True, hit)
    # Fallback: pyrealsense2 if installed
    try:
        import pyrealsense2 as rs  # type: ignore

        ctx = rs.context()
        devices = list(ctx.query_devices())
        if devices:
            name = devices[0].get_info(rs.camera_info.name)
            return ProbeResult("realsense", True, f"pyrealsense2: {name}")
    except Exception:
        pass
    return ProbeResult("realsense", False, "no RealSense USB device (lsusb / pyrealsense2)")


def probe_all(serial_port: str = "auto") -> List[ProbeResult]:
    return [probe_mega(serial_port), probe_realsense()]


def format_probe_report(results: List[ProbeResult]) -> str:
    lines = ["[tank_base] hardware probe:"]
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
    # auto
    return present
