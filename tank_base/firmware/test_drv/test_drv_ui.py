#!/usr/bin/env python3
"""Banc RR : page locale, % PWM et start/stop vers le Mega (test_drv.ino).

Usage:
  python3 test_drv_ui.py
  python3 test_drv_ui.py --port /dev/ttyACM0

Ouvre http://127.0.0.1:8765
"""
import argparse
import glob
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

import serial

PORT = None
LOCK = threading.Lock()
STATE = {"running": False, "pct": 0, "last": ""}


def find_port():
    ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
    if not ports:
        raise SystemExit("aucun /dev/ttyACM* ni /dev/ttyUSB*")
    return ports[0]


def drain() -> None:
    while PORT.in_waiting:
        line = PORT.readline().decode(errors="replace").strip()
        if line:
            STATE["last"] = line


def send_line(line: str) -> str:
    with LOCK:
        PORT.reset_input_buffer()
        PORT.write((line + "\n").encode())
        PORT.flush()
        reply = ""
        for _ in range(8):
            raw = PORT.readline().decode(errors="replace").strip()
            if not raw:
                continue
            STATE["last"] = raw
            if raw.startswith("OK") or raw.startswith("ERR"):
                reply = raw
                break
        return reply or STATE["last"]


PAGE = """<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="utf-8"/>
<title>test_drv RR</title>
<style>
  body { font-family: sans-serif; max-width: 28rem; margin: 2rem auto; }
  label { display: block; margin-bottom: 0.5rem; }
  input[type=range] { width: 100%; }
  #pct { font-size: 2rem; font-variant-numeric: tabular-nums; }
  button { font-size: 1.2rem; padding: 0.6rem 1.4rem; margin-right: 0.5rem; }
  #go { background: #1a7f37; color: white; border: 0; }
  #stop { background: #b42318; color: white; border: 0; }
  #stat { margin-top: 1rem; color: #333; white-space: pre; }
</style>
</head>
<body>
<h1>RR bench</h1>
<p>PWM pins 7 / 9. Le bouton Sens inverse le signe.</p>
<label>PWM <span id="pct">0</span> %</label>
<input id="slider" type="range" min="0" max="100" value="0"/>
<p>
  <button id="go" type="button">Start</button>
  <button id="stop" type="button">Stop</button>
  <button id="dir" type="button">Sens +</button>
</p>
<div id="stat"></div>
<script>
const slider = document.getElementById("slider");
const pct = document.getElementById("pct");
const dirBtn = document.getElementById("dir");
let sign = 1;
let running = false;
function signed() { return sign * Number(slider.value); }
function paint() {
  pct.textContent = String(signed());
  dirBtn.textContent = sign > 0 ? "Sens +" : "Sens -";
}
slider.oninput = () => { paint(); if (running) post("op=run&pct=" + signed()); };
async function post(body) {
  const r = await fetch("/cmd", {method: "POST", headers: {"Content-Type": "application/x-www-form-urlencoded"}, body});
  document.getElementById("stat").textContent = await r.text();
}
document.getElementById("go").onclick = () => { running = true; post("op=run&pct=" + signed()); };
document.getElementById("stop").onclick = () => { running = false; post("op=stop"); };
dirBtn.onclick = () => {
  sign = -sign;
  paint();
  if (running) post("op=run&pct=" + signed());
};
paint();
setInterval(async () => {
  const r = await fetch("/stat");
  const t = await r.text();
  if (t) document.getElementById("stat").textContent = t;
}, 400);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, code, body, ctype="text/plain; charset=utf-8"):
        data = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/stat"):
            with LOCK:
                drain()
            self._send(200, STATE["last"])
            return
        self._send(200, PAGE, "text/html; charset=utf-8")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        form = parse_qs(self.rfile.read(n).decode())
        op = (form.get("op") or [""])[0]
        if op == "stop":
            STATE["running"] = False
            reply = send_line("STOP")
            self._send(200, reply)
            return
        if op == "run":
            try:
                pct = int((form.get("pct") or ["0"])[0])
            except ValueError:
                self._send(400, "pct invalide")
                return
            pct = max(-100, min(100, pct))
            STATE["pct"] = pct
            STATE["running"] = True
            reply = send_line(f"RUN {pct}")
            self._send(200, reply)
            return
        self._send(400, "op inconnue")


def main():
    global PORT
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="")
    ap.add_argument("--http", type=int, default=8765)
    args = ap.parse_args()
    dev = args.port or find_port()
    PORT = serial.Serial(dev, 115200, timeout=0.3)
    print(f"Mega {dev}  http://127.0.0.1:{args.http}")
    ThreadingHTTPServer(("127.0.0.1", args.http), Handler).serve_forever()


if __name__ == "__main__":
    main()
