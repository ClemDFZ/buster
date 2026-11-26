#!/usr/bin/env python3
"""Standalone Isaac Sim entry point.

The file is intentionally executable only with Isaac Sim's Python 3.11. It
keeps all simulator-specific imports here so package discovery and unit tests
work in a normal ROS Humble shell.
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import sys


def _default_urdf() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.abspath(os.path.join(here, "..", "..", "tank_description", "urdf", "tank.urdf")),
        os.path.expanduser("~/clem_ws/buster_ws/src/tank_description/urdf/tank.urdf"),
    ]
    return next((path for path in candidates if os.path.isfile(path)), "")


def _urdf_with_local_meshes(urdf_path: str) -> str:
    """Rewrite package:// meshes to absolute paths. Isaac does not resolve ROS packages."""
    package_root = os.path.dirname(os.path.dirname(os.path.abspath(urdf_path)))
    text = open(urdf_path, encoding="utf-8").read()
    text = text.replace("package://tank_description/", package_root + "/")
    out = "/tmp/tank_isaac_tank.urdf"
    with open(out, "w", encoding="utf-8") as handle:
        handle.write(text)
    return out


def _prim_to_path(prim) -> str:
    if prim is None:
        return ""
    if isinstance(prim, str):
        return prim
    getter = getattr(prim, "GetPath", None)
    if callable(getter):
        return str(getter())
    if isinstance(prim, (list, tuple)) and prim:
        return _prim_to_path(prim[-1])
    return ""


def _find_named_parent(stage, name: str) -> str:
    for prim in stage.Traverse():
        if prim.GetName() == name and prim.GetParent():
            return str(prim.GetParent().GetPath())
    return ""


def _webrtc_ip() -> str:
    """Address the streaming client must use for the video UDP stream.

    Advertising 0.0.0.0 or omitting the address is what leaves a remote client
    connected with a black picture. Same rule as waste_isaac --livestream 1.
    """
    explicit = os.environ.get("PUBLIC_IP", "").strip()
    if explicit:
        return explicit
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


def _usable_display() -> str:
    """DISPLAY from the shell, or the local desktop if the shell forgot it.

    A Cursor or SSH terminal often has no DISPLAY even though the seat is on
    :1. Isaac then starts the viewport renderer with no swapchain and spams
    ``advanceCurrentFrame: backbuffers are not initialized``.
    """
    import subprocess

    def works(display: str) -> bool:
        env = os.environ.copy()
        env["DISPLAY"] = display
        try:
            return subprocess.call(
                ["xdpyinfo"],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            ) == 0
        except OSError:
            return False

    current = os.environ.get("DISPLAY", "").strip()
    if current and works(current):
        return current
    sockets = "/tmp/.X11-unix"
    names = []
    if os.path.isdir(sockets):
        names = sorted(name[1:] for name in os.listdir(sockets) if name.startswith("X"))
    for name in ("1", "0", *names):
        display = ":" + name
        if display != current and works(display):
            return display
    return ""


def _pin_viewport(width: int = 1280, height: int = 720) -> None:
    """The RTX view collapses to 1x1 once the camera render products exist.

    The window stays open, so a WebRTC or remote client looks connected and black.
    """
    try:
        import omni.kit.viewport.utility as viewport_utility
        window = viewport_utility.get_active_viewport_window()
        api = window.viewport_api if window is not None else viewport_utility.get_active_viewport()
        if window is not None:
            window.width = width
            window.height = height
        if api is None:
            print("tank_isaac: no viewport to size", flush=True)
            return
        api.fill_frame = True
        api.resolution = (int(width), int(height))
        print(f"tank_isaac: viewport {tuple(api.resolution)}", flush=True)
    except Exception as exc:
        print(f"tank_isaac: viewport resize failed: {exc}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--stage", default="")
    parser.add_argument("--webrtc", action="store_true")
    args = parser.parse_args()
    # SimulationApp forwards unknown argv to Kit. A bare --webrtc is not a Kit
    # flag we want; the livestream extension is enabled explicitly below.
    sys.argv = [item for item in sys.argv if item != "--webrtc"]
    try:
        from isaacsim import SimulationApp
    except ImportError as exc:
        print("tank_isaac: run this script with ~/isaacsim/python.sh", file=sys.stderr)
        print(exc, file=sys.stderr)
        return 2

    # WebRTC must follow the Isaac livestream sample: headless, so Kit passes
    # --no-window. A real X window makes the stream capture the X backbuffer,
    # which stays black (xpra and the WebRTC client both show that).
    if args.webrtc:
        os.environ.pop("DISPLAY", None)
        display = ""
        headless = True
    else:
        display = "" if args.headless else _usable_display()
        if not args.headless and not display:
            print(
                "tank_isaac: no X display for view:=local. "
                "Use headless:=true, or view:=webrtc, or export DISPLAY=:1",
                file=sys.stderr,
                flush=True,
            )
            return 2
        if display:
            os.environ["DISPLAY"] = display
            print(f"tank_isaac: framebuffer on DISPLAY={display}", flush=True)
        headless = not bool(display)
    config = {
        "headless": headless,
        "hide_ui": headless,
        "renderer": "RayTracedLighting",
        "width": 1280,
        "height": 720,
        "window_width": 1280,
        "window_height": 720,
        "anti_aliasing": 0,
    }
    public_ip = ""
    if headless and not args.webrtc:
        # No viewport: presenting a frame here is the backbuffer error.
        config["extra_args"] = [
            "--/app/window/enabled=false",
            "--/log/outputStreamLevel=error",
        ]
    else:
        config.setdefault("extra_args", []).append("--/log/outputStreamLevel=error")
    if args.webrtc:
        public_ip = _webrtc_ip()
        # The client must be told the video host up front, or signaling comes up
        # and the picture stays black.
        config["hide_ui"] = False
        config["headless"] = headless
        config["extra_args"] = [
            f"--/app/livestream/publicEndpointAddress={public_ip}",
            "--/app/livestream/port=49100",
            "--/app/livestream/allowResize=true",
            "--/app/window/drawMouse=true",
            "--/log/outputStreamLevel=error",
        ]
        print(
            f"tank_isaac: WebRTC client  {public_ip}:49100"
            "  (Isaac Sim WebRTC Streaming Client)",
            flush=True,
        )
    app = SimulationApp(config)
    if args.webrtc:
        from isaacsim.core.utils.extensions import enable_extension
        app.set_setting("/app/window/drawMouse", True)
        app.set_setting("/app/livestream/allowResize", True)
        # A dropped client must not kill the simulator.
        app.set_setting("/app/livestream/nvcf/quitOnSessionEnded", False)
        # Enable the stream before the stage exists, same order as
        # standalone_examples/.../livestream.py. Starting it after the first
        # rendered frame leaves the client connected to a dead capture device.
        enable_extension("omni.services.livestream.nvcf")
        for _ in range(10):
            app.update()
    # Camera graphs create Hydra render products. Stepping with render=False
    # waits on those products and never publishes. Headless still renders offscreen.
    render = True
    if args.webrtc:
        print(f"tank_isaac: WebRTC signaling up  {public_ip}:49100", flush=True)
    try:
        from omni.isaac.core import World
        from omni.isaac.core.objects import FixedCuboid
        from omni.isaac.core.utils.stage import add_reference_to_stage
        import numpy as np
        import carb

        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0,
                      rendering_dt=1.0 / 15.0)
        # RTX Real-Time shades nothing without a light. The selection outline
        # still draws, which is the all-black viewport in the WebRTC client.
        from pxr import Gf, UsdLux
        dome = UsdLux.DomeLight.Define(world.stage, "/World/DomeLight")
        dome.CreateIntensityAttr(3000.0)
        dome.CreateColorAttr(Gf.Vec3f(0.75, 0.75, 0.75))
        if args.stage:
            add_reference_to_stage(args.stage, "/World/Environment")
        else:
            # Deterministic two-room diagnostic scene: floor, corridor walls,
            # furniture and the three semantic object classes used by VLM tests.
            def box(name, position, scale, color):
                world.scene.add(FixedCuboid(prim_path=f"/World/Scene/{name}",
                                            name=name, position=np.array(position),
                                            scale=np.array(scale), color=np.array(color)))
            box("floor", (0, 0, -0.05), (6.0, 5.0, 0.1), (0.35, 0.35, 0.35))
            for name, pos, scale in (("wall_left", (0, 2.45, 1), (6, .1, 2)),
                                     ("wall_right", (0, -2.45, 1), (6, .1, 2)),
                                     ("wall_mid", (0, .8, 1), (.1, 3.3, 2)),
                                     ("table", (1.2, -1.0, .4), (1.0, .7, .8)),
                                     ("chair", (-1.2, 1.5, .45), (.5, .5, .9)),
                                     ("bottle", (1.2, -1.0, .95), (.08, .08, .3)),
                                     ("cup", (-1.2, 1.5, .95), (.12, .12, .15))):
                box(name, pos, scale, (0.2, 0.5, 0.8) if name in ("bottle", "cup") else (0.55, 0.35, 0.2))
        # Prefer a cached USD; otherwise import the shared Tank URDF once. The
        # generated USD is deliberately kept outside the source package.
        robot_usd = os.environ.get("TANK_ISAAC_ROBOT_USD", "")
        imported_prim = None
        if robot_usd and os.path.isfile(robot_usd):
            add_reference_to_stage(robot_usd, "/World/Tank")
            imported_prim = "/World/Tank"
        else:
            urdf = os.environ.get("TANK_ISAAC_URDF", "") or _default_urdf()
            if urdf and os.path.isfile(urdf):
                try:
                    from isaacsim.core.utils.extensions import enable_extension
                    enable_extension("isaacsim.asset.importer.urdf")
                    import omni.kit.commands
                    from isaacsim.asset.importer.urdf import _urdf
                    cfg = _urdf.ImportConfig()
                    # Keep fixed frames (camera optical links) so the ROS graphs
                    # can parent sensors to them. Merging would delete those prims.
                    cfg.merge_fixed_joints = False
                    cfg.fix_base = False
                    status, prim = omni.kit.commands.execute(
                        "URDFParseAndImportFile",
                        urdf_path=_urdf_with_local_meshes(urdf),
                        import_config=cfg,
                    )
                    imported_prim = prim
                    carb.log_info(f"tank_isaac: imported {urdf} -> {prim} ({status})")
                except Exception as exc:  # Isaac importer versions differ.
                    carb.log_error(f"tank_isaac: URDF import failed: {exc}")
            else:
                carb.log_warn("tank_isaac: set TANK_ISAAC_ROBOT_USD or "
                              "TANK_ISAAC_URDF to add the Tank to the stage")
        robot_prim = _prim_to_path(imported_prim)
        if not robot_prim:
            robot_prim = _find_named_parent(world.stage, "base_footprint")
        if robot_prim:
            # Spawn in the open floor. The default origin sits inside wall_mid
            # (x=0, y -0.85..2.45), so PhysX pushes the chassis out or pins it.
            from pxr import UsdGeom
            spawn = world.stage.GetPrimAtPath(robot_prim)
            if spawn.IsValid():
                UsdGeom.XformCommonAPI(spawn).SetTranslate(Gf.Vec3d(-2.0, -1.0, 0.0))
        rig = None
        try:
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            from isaac_sensors import IsaacRig
            rig = IsaacRig(world, robot_prim)
            rig.setup_scene()
        except Exception as exc:
            carb.log_error(f"tank_isaac: sensor rig failed: {exc}")
        world.reset()
        _pin_viewport()
        # The articulation view must be created while PhysX is running. Created
        # on a stopped timeline it returns the spawn pose forever and ignores
        # every velocity command.
        world.play()
        for _ in range(3):
            world.step(render=True)
        if rig is not None:
            try:
                rig.start()
            except Exception as exc:
                carb.log_error(f"tank_isaac: sensor start failed: {exc}")
                rig = None
        if args.webrtc or not headless:
            from omni.isaac.core.utils.viewports import set_camera_view
            set_camera_view(eye=[3.2, -2.4, 2.2], target=[0.0, 0.0, 0.5])
        # reset() leaves the timeline stopped: PhysX does not integrate bodies, so
        # the chassis hangs in place and velocity commands do nothing.
        world.play()
        carb.log_info("tank_isaac: Isaac stage ready (120 Hz physics, 15 Hz cameras)")
        print("tank_isaac: sim up (120 Hz physics, 15 Hz cameras)", flush=True)
        steps = 0
        while app.is_running():
            world.step(render=render)
            steps += 1
            if steps in (1, 30):
                _pin_viewport()
            if rig is not None:
                try:
                    rig.step()
                except Exception as exc:
                    carb.log_error(f"tank_isaac: sensor step failed: {exc}")
                    rig = None
    finally:
        app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
