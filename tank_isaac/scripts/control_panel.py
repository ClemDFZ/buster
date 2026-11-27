#!/usr/bin/env python3
"""Web panel: base joysticks, turret joystick, both camera images.

Left stick: planar velocity. Right stick: yaw rate. Third stick: pan/tilt
rate on /pantilt/cmd_vel (angular.z = pan deg/s, angular.y = tilt deg/s).
Stick right pans negative, stick up tilts positive. Full scale is 22.5 and 11.25 deg/s.

The two pictures are the robot cameras, not the Isaac viewport:
  RealSense  /camera/camera/color/image_raw   fixed on the chassis
  Tourelle   /csi_cam/image_raw               moves with pan/tilt

A silent browser sends one zero command on both topics and stops.
"""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

try:
    import cv2
    import numpy as np
except ImportError:  # panel still drives the base if OpenCV is missing
    cv2 = None
    np = None

PAGE = r"""<!doctype html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Tank panel</title><style>
html,body{margin:0;background:#14161a;color:#dde;font:15px system-ui;touch-action:none;user-select:none}
#top{padding:10px 16px;display:flex;gap:16px;align-items:center}
#top input{flex:1;height:34px}
#val{min-width:11em;text-align:right;font-variant-numeric:tabular-nums}
#cams{display:flex;gap:8px;padding:0 12px}
figure{margin:0;flex:1;min-width:0}
img{width:100%;height:32vh;object-fit:contain;background:#000;border-radius:8px}
figcaption{color:#99a;font-size:13px;padding:4px 2px}
#row{display:flex;justify-content:space-around;align-items:center;height:42vh}
.pad{position:relative;width:min(28vw,240px);height:min(28vw,240px);border-radius:50%;
background:#1f2329;border:2px solid #3a414b}
.knob{position:absolute;width:32%;height:32%;border-radius:50%;background:#4aa3ff;left:34%;top:34%}
.lbl{position:absolute;top:-26px;width:100%;text-align:center;color:#99a}
#st{padding:8px 16px;color:#99a}
</style></head><body>
<div id="top"><b>Vitesse max</b><input id="vmax" type="range" min="5" max="100" value="50">
<span id="val"></span></div>
<div id="cams">
<figure><img src="/cam/realsense" alt="RealSense">
<figcaption>RealSense, fixe sur le châssis</figcaption></figure>
<figure><img src="/cam/csi" alt="Tourelle">
<figcaption>Tourelle CSI, suit pan / tilt</figcaption></figure>
</div>
<div id="row">
<div class="pad" id="L"><div class="lbl">Déplacement (X/Y)</div><div class="knob"></div></div>
<div class="pad" id="R"><div class="lbl">Lacet</div><div class="knob"></div></div>
<div class="pad" id="T"><div class="lbl">Tourelle (pan / tilt)</div><div class="knob"></div></div>
</div>
<div id="st">connexion…</div>
<script>
const LIM={vx:%VX%,vy:%VY%,wz:%WZ%,pan:%PAN%,tilt:%TILT%};
const sticks={L:{x:0,y:0},R:{x:0,y:0},T:{x:0,y:0}};
const vmax=document.getElementById('vmax'),val=document.getElementById('val');
function pad(id,lockY){
  const el=document.getElementById(id),k=el.querySelector('.knob');
  let pid=null;
  function set(e){
    const r=el.getBoundingClientRect(),R=r.width/2;
    let dx=(e.clientX-r.left-R)/R,dy=(e.clientY-r.top-R)/R;
    if(lockY)dy=0;
    const m=Math.hypot(dx,dy);if(m>1){dx/=m;dy/=m}
    sticks[id]={x:dx,y:dy};
    k.style.left=(34+dx*34)+'%';k.style.top=(34+dy*34)+'%';
  }
  function rel(){pid=null;sticks[id]={x:0,y:0};k.style.left='34%';k.style.top='34%'}
  el.addEventListener('pointerdown',e=>{pid=e.pointerId;el.setPointerCapture(pid);set(e)});
  el.addEventListener('pointermove',e=>{if(e.pointerId===pid)set(e)});
  el.addEventListener('pointerup',rel);el.addEventListener('pointercancel',rel);
}
pad('L',false);pad('R',true);pad('T',false);
function cmd(){
  const s=vmax.value/100;
  // Screen up = forward. Screen left = +y. Right stick right = clockwise.
  // Turret stick right = pan-, stick up = tilt+.
  return {vx:-sticks.L.y*LIM.vx*s,vy:-sticks.L.x*LIM.vy*s,wz:-sticks.R.x*LIM.wz*s,
          pan:-sticks.T.x*LIM.pan,tilt:-sticks.T.y*LIM.tilt};
}
setInterval(async()=>{
  const c=cmd();
  val.textContent=`${(vmax.value/100*LIM.vx).toFixed(2)} m/s · ${(vmax.value/100*LIM.wz).toFixed(2)} rad/s`;
  try{
    await fetch('/cmd',{method:'POST',body:JSON.stringify(c)});
    document.getElementById('st').textContent=
      `vx ${c.vx.toFixed(2)}  vy ${c.vy.toFixed(2)}  wz ${c.wz.toFixed(2)}  pan ${c.pan.toFixed(0)}°/s  tilt ${c.tilt.toFixed(0)}°/s`;
  }catch(e){document.getElementById('st').textContent='hors ligne'}
},50);
</script></body></html>"""

CAMERAS = {
    "realsense": "/camera/camera/color/image_raw",
    "csi": "/csi_cam/image_raw",
}


def _to_jpeg(msg: Image) -> bytes | None:
    if cv2 is None or msg.height <= 0 or msg.width <= 0 or not msg.data:
        return None
    enc = (msg.encoding or "").lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    try:
        if enc == "rgb8":
            img = cv2.cvtColor(raw.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
        elif enc == "bgr8":
            img = raw.reshape((msg.height, msg.width, 3))
        elif enc == "rgba8":
            img = cv2.cvtColor(raw.reshape((msg.height, msg.width, 4)), cv2.COLOR_RGBA2BGR)
        else:
            return None
    except ValueError:
        return None
    if msg.width > 640:
        img = cv2.resize(img, (640, max(1, int(msg.height * 640 / msg.width))))
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
    return buf.tobytes() if ok else None


class Panel(Node):
    def __init__(self) -> None:
        super().__init__("tank_control_panel")
        self.declare_parameter("port", 8780)
        self.declare_parameter("max_vx", 0.6)
        self.declare_parameter("max_vy", 0.6)
        self.declare_parameter("max_wz", 1.5)
        self.declare_parameter("max_pan_dps", 22.5)
        self.declare_parameter("max_tilt_dps", 11.25)
        self.declare_parameter("topic", "/cmd_vel")
        self.pub = self.create_publisher(Twist, self.get_parameter("topic").value, 10)
        self.pantilt_pub = self.create_publisher(Twist, "/pantilt/cmd_vel", 10)
        self._last = 0.0
        self._moving = False
        self._lock = threading.Lock()
        self._jpeg: dict[str, bytes] = {}
        self._jpeg_at: dict[str, float] = {}
        for name, topic in CAMERAS.items():
            self.create_subscription(
                Image, topic, lambda msg, key=name: self._on_image(key, msg), qos_profile_sensor_data
            )
        self.create_timer(0.05, self._watchdog)

    def limits(self):
        names = ("max_vx", "max_vy", "max_wz", "max_pan_dps", "max_tilt_dps")
        return tuple(float(self.get_parameter(n).value) for n in names)

    def jpeg(self, name: str) -> bytes | None:
        with self._lock:
            return self._jpeg.get(name)

    def _on_image(self, name: str, msg: Image) -> None:
        now = time.monotonic()
        if now - self._jpeg_at.get(name, 0.0) < 0.1:
            return
        frame = _to_jpeg(msg)
        if frame is None:
            return
        with self._lock:
            self._jpeg[name] = frame
            self._jpeg_at[name] = now

    def publish(self, vx: float, vy: float, wz: float, pan: float, tilt: float) -> None:
        mx, my, mw, mp, mt = self.limits()
        base = Twist()
        base.linear.x = max(-mx, min(mx, vx))
        base.linear.y = max(-my, min(my, vy))
        base.angular.z = max(-mw, min(mw, wz))
        turret = Twist()
        turret.angular.z = max(-mp, min(mp, pan))
        turret.angular.y = max(-mt, min(mt, tilt))
        with self._lock:
            self._last = time.monotonic()
            self._moving = bool(
                base.linear.x or base.linear.y or base.angular.z or turret.angular.z or turret.angular.y
            )
        self.pub.publish(base)
        self.pantilt_pub.publish(turret)

    def _watchdog(self) -> None:
        with self._lock:
            stale = self._moving and time.monotonic() - self._last > 0.3
            if stale:
                self._moving = False
        if stale:
            self.pub.publish(Twist())
            self.pantilt_pub.publish(Twist())


def make_handler(node: Panel):
    vx, vy, wz, pan, tilt = node.limits()
    page = (
        PAGE.replace("%VX%", str(vx))
        .replace("%VY%", str(vy))
        .replace("%WZ%", str(wz))
        .replace("%PAN%", str(pan))
        .replace("%TILT%", str(tilt))
        .encode()
    )

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
                return
            name = path.removeprefix("/cam/").strip("/")
            if name not in CAMERAS:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    frame = node.jpeg(name)
                    if frame:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return

        def do_POST(self):
            try:
                body = self.rfile.read(int(self.headers.get("Content-Length", "0")))
                data = json.loads(body or b"{}")
                node.publish(
                    float(data.get("vx", 0.0)),
                    float(data.get("vy", 0.0)),
                    float(data.get("wz", 0.0)),
                    float(data.get("pan", 0.0)),
                    float(data.get("tilt", 0.0)),
                )
                self.send_response(204)
            except (ValueError, TypeError):
                self.send_response(400)
            self.end_headers()

    return Handler


def main() -> None:
    rclpy.init()
    node = Panel()
    port = int(node.get_parameter("port").value)
    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"control panel on http://0.0.0.0:{port}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
            node.pantilt_pub.publish(Twist())
        except Exception:
            pass
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
