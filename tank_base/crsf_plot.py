#!/usr/bin/env python3
"""Page Orin : graphes des canaux CRSF émis par le Mega (lignes RC,)."""

import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

PORT_DEV = "/dev/ttyACM0"
BAUD = 115200
HTTP_PORT = 8777
HISTORY = 200

_lock = threading.Lock()
_hist = [deque(maxlen=HISTORY) for _ in range(16)]
_lq = 0
_stamp = 0
_ok = False


def _reader() -> None:
    global _lq, _stamp, _ok
    while True:
        try:
            ser = serial.Serial(PORT_DEV, BAUD, timeout=0.2)
        except serial.SerialException:
            time.sleep(1.0)
            continue
        buf = b""
        try:
            while True:
                chunk = ser.read(256)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf or b"\x00" in buf:
                    cut = len(buf)
                    for sep in (b"\n", b"\x00"):
                        i = buf.find(sep)
                        if i >= 0:
                            cut = min(cut, i)
                    line = buf[:cut].decode("ascii", errors="ignore").strip()
                    buf = buf[cut + 1 :]
                    if not line.startswith("RC,"):
                        continue
                    parts = line.split(",")
                    if len(parts) < 18:
                        continue
                    try:
                        stamp = int(parts[1])
                        lq = int(parts[2])
                        ch = [int(parts[3 + i]) for i in range(16)]
                    except ValueError:
                        continue
                    with _lock:
                        _stamp = stamp
                        _lq = lq
                        _ok = True
                        for i, v in enumerate(ch):
                            _hist[i].append(v)
        except serial.SerialException:
            time.sleep(1.0)
        finally:
            try:
                ser.close()
            except Exception:
                pass


PAGE = """<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>CRSF</title>
<style>
  body { margin: 0; background: #121418; color: #e8eaed; font: 14px/1.3 sans-serif; }
  header { padding: 12px 16px; display: flex; gap: 16px; align-items: baseline; }
  h1 { font-size: 16px; margin: 0; }
  .muted { color: #9aa0a6; }
  .grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(280px, 1fr)); gap: 8px; padding: 0 12px 16px; }
  .card { background: #1c2026; border-radius: 8px; padding: 8px; }
  canvas { width: 100%; height: 72px; display: block; }
  .row { display: flex; justify-content: space-between; }
</style>
</head>
<body>
<header>
  <h1>Canaux CRSF</h1>
  <span id="meta" class="muted">attente Mega…</span>
</header>
<div class="grid" id="grid"></div>
<script>
const N = 16;
const grid = document.getElementById("grid");
const cards = [];
for (let i = 0; i < N; i++) {
  const el = document.createElement("div");
  el.className = "card";
  el.innerHTML = `<div class="row"><b>CH${i + 1}</b><span class="v muted">—</span></div><canvas></canvas>`;
  grid.appendChild(el);
  cards.push({ v: el.querySelector(".v"), c: el.querySelector("canvas") });
}
function draw(canvas, samples) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = w * dpr; canvas.height = h * dpr;
  const g = canvas.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  g.strokeStyle = "#3c4450";
  g.beginPath();
  const mid = h * (1 - (1500 - 800) / 1400);
  g.moveTo(0, mid); g.lineTo(w, mid); g.stroke();
  if (!samples.length) return;
  g.strokeStyle = "#7cb7ff";
  g.lineWidth = 1.5;
  g.beginPath();
  samples.forEach((us, i) => {
    const x = samples.length < 2 ? 0 : (i / (samples.length - 1)) * (w - 1);
    const y = h - ((Math.min(2200, Math.max(800, us)) - 800) / 1400) * (h - 4) - 2;
    if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
  });
  g.stroke();
}
async function tick() {
  try {
    const r = await fetch("/samples");
    const j = await r.json();
    document.getElementById("meta").textContent =
      j.ok ? `LQ ${j.lq}  ·  t ${j.t} ms` : "pas de trame RC";
    j.ch.forEach((samples, i) => {
      const last = samples.length ? samples[samples.length - 1] : null;
      cards[i].v.textContent = last == null ? "—" : `${last} µs`;
      draw(cards[i].c, samples);
    });
  } catch (e) {
    document.getElementById("meta").textContent = "page déconnectée";
  }
}
setInterval(tick, 100);
tick();
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        if self.path.startswith("/samples"):
            with _lock:
                payload = {
                    "ok": _ok,
                    "lq": _lq,
                    "t": _stamp,
                    "ch": [list(h) for h in _hist],
                }
            body = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        body = PAGE.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main() -> None:
    threading.Thread(target=_reader, daemon=True).start()
    httpd = ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler)
    print(f"CRSF plots → http://0.0.0.0:{HTTP_PORT}/  serial {PORT_DEV}", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
