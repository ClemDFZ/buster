#!/usr/bin/env python3
"""Two-joystick web panel publishing /cmd_vel.

Left stick: planar velocity (speed proportional to deflection).
Right stick: yaw rate. Slider: maximum speed as a fraction of the limits the
isaac_ros_bridge enforces anyway (max_vx, max_vy, max_wz).

Safety: the panel publishes only while the browser keeps posting. A silent
browser, a closed tab or a lost network sends one zero Twist and stops.
"""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

PAGE = r"""<!doctype html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Tank panel</title><style>
html,body{margin:0;height:100%;background:#14161a;color:#dde;font:15px system-ui;touch-action:none;user-select:none}
#top{padding:10px 16px;display:flex;gap:16px;align-items:center}
#top input{flex:1;height:34px}
#val{min-width:11em;text-align:right;font-variant-numeric:tabular-nums}
#row{display:flex;justify-content:space-around;align-items:center;height:calc(100% - 120px)}
.pad{position:relative;width:min(38vw,300px);height:min(38vw,300px);border-radius:50%;
background:#1f2329;border:2px solid #3a414b}
.knob{position:absolute;width:32%;height:32%;border-radius:50%;background:#4aa3ff;left:34%;top:34%}
.lbl{position:absolute;top:-26px;width:100%;text-align:center;color:#99a}
#st{padding:0 16px;color:#99a}
</style></head><body>
<div id="top"><b>Vitesse max</b><input id="vmax" type="range" min="5" max="100" value="50">
<span id="val"></span></div>
<div id="row">
<div class="pad" id="L"><div class="lbl">Déplacement (X/Y)</div><div class="knob"></div></div>
<div class="pad" id="R"><div class="lbl">Lacet</div><div class="knob"></div></div></div>
<div id="st">connexion…</div>
<script>
const LIM={vx:%VX%,vy:%VY%,wz:%WZ%};
const sticks={L:{x:0,y:0},R:{x:0,y:0}};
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
pad('L',false);pad('R',true);
function cmd(){
  const s=vmax.value/100;
  // Screen up = forward (+x). Screen left = +y (ROS left). Right = clockwise = -wz.
  return {vx:-sticks.L.y*LIM.vx*s,vy:-sticks.L.x*LIM.vy*s,wz:-sticks.R.x*LIM.wz*s};
}
setInterval(async()=>{
  const c=cmd();
  val.textContent=`${(vmax.value/100*LIM.vx).toFixed(2)} m/s · ${(vmax.value/100*LIM.wz).toFixed(2)} rad/s`;
  try{
    await fetch('/cmd',{method:'POST',body:JSON.stringify(c)});
    document.getElementById('st').textContent=
      `vx ${c.vx.toFixed(2)}  vy ${c.vy.toFixed(2)}  wz ${c.wz.toFixed(2)}`;
  }catch(e){document.getElementById('st').textContent='hors ligne'}
},50);
</script></body></html>"""


class Panel(Node):
    def __init__(self) -> None:
        super().__init__("tank_control_panel")
        self.declare_parameter("port", 8780)
        self.declare_parameter("max_vx", 0.6)
        self.declare_parameter("max_vy", 0.6)
        self.declare_parameter("max_wz", 1.5)
        self.declare_parameter("topic", "/cmd_vel")
        self.pub = self.create_publisher(Twist, self.get_parameter("topic").value, 10)
        self._last = 0.0
        self._moving = False
        self._lock = threading.Lock()
        self.create_timer(0.05, self._watchdog)

    def limits(self):
        return tuple(float(self.get_parameter(n).value) for n in ("max_vx", "max_vy", "max_wz"))

    def publish(self, vx: float, vy: float, wz: float) -> None:
        mx, my, mw = self.limits()
        msg = Twist()
        msg.linear.x = max(-mx, min(mx, vx))
        msg.linear.y = max(-my, min(my, vy))
        msg.angular.z = max(-mw, min(mw, wz))
        with self._lock:
            self._last = time.monotonic()
            self._moving = bool(msg.linear.x or msg.linear.y or msg.angular.z)
        self.pub.publish(msg)

    def _watchdog(self) -> None:
        with self._lock:
            stale = self._moving and time.monotonic() - self._last > 0.3
            if stale:
                self._moving = False
        if stale:
            self.pub.publish(Twist())


def make_handler(node: Panel):
    vx, vy, wz = node.limits()
    page = (PAGE.replace("%VX%", str(vx)).replace("%VY%", str(vy)).replace("%WZ%", str(wz))).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.end_headers()
            self.wfile.write(page)

        def do_POST(self):
            try:
                body = self.rfile.read(int(self.headers.get("Content-Length", "0")))
                data = json.loads(body or b"{}")
                node.publish(float(data.get("vx", 0.0)), float(data.get("vy", 0.0)),
                             float(data.get("wz", 0.0)))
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
        except Exception:
            pass  # context already shut down by SIGINT
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
