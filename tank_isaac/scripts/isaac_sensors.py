#!/usr/bin/env python3
"""Isaac Sim cameras, ground-truth topics and kinematic holonomic drive.

Imported only after SimulationApp exists. OmniGraph node names differ between
Isaac 4.5 and 5; the first bundle that builds a clock graph is kept. If a
graph cannot be built, the same topic is published from this process instead.
"""
from __future__ import annotations

import importlib.util
import math
import os
import sys
import time

import numpy as np


def _load_contract():
    """Load the pure contract module without requiring the ROS site-packages."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, "..", "tank_isaac", "contract.py"),
        os.path.expanduser("~/clem_ws/buster_ws/src/tank_isaac/tank_isaac/contract.py"),
        os.path.expanduser("~/tank_ws/src/tank_isaac/tank_isaac/contract.py"),
    ]
    candidates.extend(
        os.path.join(entry, "tank_isaac", "contract.py") for entry in sys.path
    )
    for path in candidates:
        if os.path.isfile(path):
            spec = importlib.util.spec_from_file_location("tank_isaac_contract", path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
    import tank_isaac.contract as module
    return module


_contract = _load_contract()
integrate_planar = _contract.integrate_planar
limited_tilt = _contract.limited_tilt
mecanum_wheel_speeds = _contract.mecanum_wheel_speeds

WHEEL_JOINTS = ("FL_joint", "FR_wheel_joint", "RL_joint", "RR_joint")
# Open floor in the diagnostic scene: x -3..3, y -2.2..2.2, clear of wall_mid
# (x=0, y -0.85..2.45), table (1.2,-1.0) and chair (-1.2,1.5).
SPAWN_XY = (-2.0, -1.0)
PAN_LIMIT = math.pi

BUNDLES = (
    {
        "tick": "omni.graph.action.OnPlaybackTick",
        "render": "isaacsim.core.nodes.IsaacCreateRenderProduct",
        "camera": "isaacsim.ros2.bridge.ROS2CameraHelper",
        "camera_info": "isaacsim.ros2.bridge.ROS2CameraInfoHelper",
        "clock": "isaacsim.ros2.bridge.ROS2PublishClock",
        "odom": "isaacsim.ros2.bridge.ROS2PublishOdometry",
        "compute_odom": "isaacsim.core.nodes.IsaacComputeOdometry",
        "read_time": "isaacsim.core.nodes.IsaacReadSimulationTime",
        "joints": "isaacsim.ros2.bridge.ROS2PublishJointState",
        "imu": "isaacsim.ros2.bridge.ROS2PublishImu",
        "read_imu": "isaacsim.sensors.physics.IsaacReadIMU",
    },
    {
        "tick": "omni.graph.action.OnPlaybackTick",
        "render": "omni.isaac.core_nodes.IsaacCreateRenderProduct",
        "camera": "omni.isaac.ros2_bridge.ROS2CameraHelper",
        "camera_info": "omni.isaac.ros2_bridge.ROS2CameraInfoHelper",
        "clock": "omni.isaac.ros2_bridge.ROS2PublishClock",
        "odom": "omni.isaac.ros2_bridge.ROS2PublishOdometry",
        "compute_odom": "omni.isaac.core_nodes.IsaacComputeOdometry",
        "read_time": "omni.isaac.core_nodes.IsaacReadSimulationTime",
        "joints": "omni.isaac.ros2_bridge.ROS2PublishJointState",
        "imu": "omni.isaac.ros2_bridge.ROS2PublishImu",
        "read_imu": "omni.isaac.sensor.IsaacReadIMU",
    },
)


def _log(message: str) -> None:
    try:
        import carb
        carb.log_info(message)
    except Exception:
        print(message, flush=True)


def _warn(message: str) -> None:
    try:
        import carb
        carb.log_warn(message)
    except Exception:
        print(message, flush=True)


def find_prim(stage, name: str) -> str:
    for prim in stage.Traverse():
        if prim.GetName() == name:
            return str(prim.GetPath())
    return ""


def articulation_root(stage, hint: str = "") -> str:
    """PhysX articulation root. The URDF wrapper prim is not always that root."""
    from pxr import UsdPhysics

    roots = [
        str(prim.GetPath())
        for prim in stage.Traverse()
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    if hint:
        for path in roots:
            if path == hint or path.startswith(hint.rstrip("/") + "/"):
                return path
    if roots:
        return roots[0]
    return find_prim(stage, "base_link") or hint


def _target(path: str):
    """OmniGraph target inputs take a path list, not a string."""
    import usdrt

    return [usdrt.Sdf.Path(path)]


def _pinhole(cam, hfov_deg: float, width: int, height: int) -> None:
    from pxr import Gf

    aperture = 20.955
    focal = aperture / (2.0 * math.tan(math.radians(hfov_deg) * 0.5))
    cam.CreateHorizontalApertureAttr(aperture)
    cam.CreateVerticalApertureAttr(aperture * (float(height) / float(width)))
    cam.CreateFocalLengthAttr(focal)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 12.0))
    cam.CreateFocusDistanceAttr(1.5)


def _make_optical_camera(stage, parent: str, name: str, hfov_deg: float, width: int, height: int) -> str:
    """USD cameras look along -Z. A 180 deg roll about X matches an optical +Z frame."""
    from pxr import UsdGeom

    path = parent.rstrip("/") + "/" + name
    cam = UsdGeom.Camera.Define(stage, path)
    _pinhole(cam, hfov_deg, width, height)
    xform = UsdGeom.Xformable(cam.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddRotateXOp().Set(180.0)
    return path


class IsaacRig:
    def __init__(self, world, robot_prim: str = "") -> None:
        self.world = world
        self.robot_prim = robot_prim or ""
        self.bundle = None
        self.clock_ok = False
        self.odom_ok = False
        self.joints_ok = False
        self._node = None
        self._art = None
        self._imu = None
        self._dof_names: list = []
        self._twist = (0.0, 0.0, 0.0)
        self._pan_dps = 0.0
        self._tilt_dps = 0.0
        self._last_pantilt = 0.0
        self._pan = 0.0
        self._tilt = 0.0
        self._wheel_pos = [0.0, 0.0, 0.0, 0.0]
        self._publishers = {}

    def setup_scene(self) -> None:
        self._drop_wheel_contacts()
        self._enable_bridge()
        self.bundle = self._pick_bundle()
        if self.bundle is None:
            _warn("tank_isaac: no ROS 2 OmniGraph bundle worked; Python fallbacks will publish")
            return
        self._build_sensors()

    def _drop_wheel_contacts(self) -> None:
        """Wheels are visual only. Mecanum rollers are not modelled, so wheel-floor
        friction only adds drift and kills yaw. The chassis box carries the contact;
        the real Mega closes the loop on IMU and wheel odometry instead."""
        from pxr import PhysxSchema, UsdPhysics, UsdShade

        root = self.robot_prim or ""
        if not root:
            return
        stage = self.world.stage
        # Zero friction on every robot collider. Velocity is imposed on the root
        # each physics step, so friction only fights the commanded yaw and
        # produces the drift. "min" combine makes the floor's friction irrelevant.
        mat_path = "/World/PhysicsMaterials/TankZeroFriction"
        mat = UsdShade.Material.Define(stage, mat_path)
        mat_api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        mat_api.CreateStaticFrictionAttr(0.0)
        mat_api.CreateDynamicFrictionAttr(0.0)
        mat_api.CreateRestitutionAttr(0.0)
        physx_mat = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
        physx_mat.CreateFrictionCombineModeAttr("min")
        physx_mat.CreateRestitutionCombineModeAttr("min")
        count = 0
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if not (path == root or path.startswith(root.rstrip("/") + "/")):
                continue
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    mat, UsdShade.Tokens.strongerThanDescendants, "physics")
                count += 1
        _log(f"tank_isaac: zero-friction material on {count} robot colliders")

    def _physics_drive(self, _step_size: float) -> None:
        """Runs every physics step (120 Hz), not once per rendered frame."""
        if self._art is None:
            return
        vx, vy, wz = self._twist
        try:
            pos, quat = self._art.get_world_pose()
            w, x, y, zz = [float(v) for v in quat]
            yaw = math.atan2(2.0 * (w * zz + x * y), 1.0 - 2.0 * (y * y + zz * zz))
            vel = self._art.get_linear_velocity()
            vz = float(vel[2])
            c, s = math.cos(yaw), math.sin(yaw)
            self._art.set_linear_velocity(np.array([c * vx - s * vy, s * vx + c * vy, vz]))
            self._art.set_angular_velocity(np.array([0.0, 0.0, wz]))
        except Exception as exc:
            _warn(f"tank_isaac: velocity drive failed: {exc}")

    def start(self) -> None:
        """Call after world.reset(), once PhysX has built the articulation."""
        self._init_articulation()
        if self._art is not None:
            # The USD translate alone did not move the PhysX root. Set the pose on
            # the articulation so the chassis starts clear of wall_mid.
            try:
                self._art.set_world_pose(np.array([SPAWN_XY[0], SPAWN_XY[1], 0.0]),
                                         np.array([1.0, 0.0, 0.0, 0.0]))
                _log(f"tank_isaac: spawned at {SPAWN_XY}")
            except Exception as exc:
                _warn(f"tank_isaac: spawn set_world_pose failed: {exc}")
        if self._art is not None:
            try:
                self.world.add_physics_callback("tank_drive", self._physics_drive)
            except Exception as exc:
                _warn(f"tank_isaac: physics drive callback failed: {exc}")
        if self.bundle is not None and not self.joints_ok:
            self._joint_graph()
        if self._imu is not None:
            try:
                self._imu.initialize()
            except Exception as exc:
                _warn(f"tank_isaac: IMU initialize failed: {exc}")
        self._init_ros()

    def step(self) -> None:
        if self._node is not None:
            import rclpy
            rclpy.spin_once(self._node, timeout_sec=0.0)
        # step() runs once per rendered frame, so integrate on the rendering dt.
        dt = 1.0 / 15.0
        getter = getattr(self.world, "get_rendering_dt", None)
        if callable(getter):
            try:
                dt = float(getter()) or dt
            except Exception:
                pass
        self._apply_motion(dt)
        self._publish_fallbacks()

    def _enable_bridge(self) -> None:
        try:
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension("isaacsim.ros2.bridge")
        except Exception:
            try:
                from omni.isaac.core.utils.extensions import enable_extension
                enable_extension("omni.isaac.ros2_bridge")
            except Exception as exc:
                _warn(f"tank_isaac: ROS 2 bridge extension not enabled: {exc}")

    def _edit(self, path: str, nodes, connects, values) -> None:
        import omni.graph.core as og
        og.Controller.edit(
            {"graph_path": path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: nodes,
                og.Controller.Keys.CONNECT: connects,
                og.Controller.Keys.SET_VALUES: values,
            },
        )

    def _pick_bundle(self) -> dict | None:
        for bundle in BUNDLES:
            try:
                self._edit(
                    "/Graph/TankClockProbe",
                    [
                        ("OnTick", bundle["tick"]),
                        ("ReadSimTime", bundle["read_time"]),
                        ("PublishClock", bundle["clock"]),
                    ],
                    [
                        ("OnTick.outputs:tick", "PublishClock.inputs:execIn"),
                        ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                    ],
                    [("PublishClock.inputs:topicName", "/clock")],
                )
                self.clock_ok = True
                _log(f"tank_isaac: ROS graph bundle {bundle['camera']}")
                return bundle
            except Exception as exc:
                _warn(f"tank_isaac: bundle {bundle['clock']} failed: {exc}")
        return None

    def _build_sensors(self) -> None:
        stage = self.world.stage
        color_link = find_prim(stage, "camera_color_optical_frame") or find_prim(
            stage, "realsense_color_optical_frame"
        )
        csi_link = find_prim(stage, "csi_optical_frame")
        if color_link:
            color_cam = _make_optical_camera(stage, color_link, "rs_color", 69.0, 640, 480)
            self._camera_graph(
                "/Graph/TankRealSense",
                color_cam,
                640,
                480,
                [
                    ("Rgb", "rgb", "/camera/camera/color/image_raw", "camera_color_optical_frame"),
                    ("Depth", "depth", "/camera/camera/depth/image_rect_raw", "camera_color_optical_frame"),
                    ("Info", "camera_info", "/camera/camera/color/camera_info", "camera_color_optical_frame"),
                    (
                        "DepthInfo",
                        "camera_info",
                        "/camera/camera/aligned_depth_to_color/camera_info",
                        "camera_color_optical_frame",
                    ),
                ],
            )
            self._camera_graph(
                "/Graph/TankRealSensePoints",
                color_cam,
                640,
                480,
                [("Points", "depth_pcl", "/camera/camera/depth/color/points", "camera_color_optical_frame")],
            )
        else:
            _warn("tank_isaac: camera optical frame not in the stage; RealSense graph skipped")
        if csi_link:
            csi_cam = _make_optical_camera(stage, csi_link, "csi_color", 62.0, 1280, 720)
            self._camera_graph(
                "/Graph/TankCsi",
                csi_cam,
                1280,
                720,
                [
                    ("Rgb", "rgb", "/csi_cam/image_raw", "csi_optical_frame"),
                    ("Info", "camera_info", "/csi_cam/camera_info", "csi_optical_frame"),
                ],
            )
        else:
            _warn("tank_isaac: csi_optical_frame not in the stage; CSI graph skipped")
        # IsaacComputeOdometry differentiates set_world_pose, so a stopped robot
        # still reports a large twist. The drive publishes /tank/odom_gt itself.
        # The URDF importer rewrites mpu_joint off the body axes, and a PhysX IMU
        # on that link swings. The ROS bridge synthesizes /imu/data_raw instead.

    def _camera_graph(self, path: str, camera_prim: str, width: int, height: int, streams) -> None:
        bundle = self.bundle
        nodes = [
            ("OnTick", bundle["tick"]),
            ("CreateRenderProduct", bundle["render"]),
        ]
        connects = [("OnTick.outputs:tick", "CreateRenderProduct.inputs:execIn")]
        values = [
            ("CreateRenderProduct.inputs:cameraPrim", _target(camera_prim)),
            ("CreateRenderProduct.inputs:width", int(width)),
            ("CreateRenderProduct.inputs:height", int(height)),
        ]
        for name, kind, topic, frame in streams:
            if kind == "camera_info":
                nodes.append((name, bundle["camera_info"]))
                connects.append(("CreateRenderProduct.outputs:execOut", f"{name}.inputs:execIn"))
                connects.append(
                    ("CreateRenderProduct.outputs:renderProductPath", f"{name}.inputs:renderProductPath")
                )
                values.extend(
                    [
                        (f"{name}.inputs:topicName", topic),
                        (f"{name}.inputs:frameId", frame),
                        (f"{name}.inputs:nodeNamespace", ""),
                    ]
                )
                continue
            nodes.append((name, bundle["camera"]))
            connects.append(("CreateRenderProduct.outputs:execOut", f"{name}.inputs:execIn"))
            connects.append(
                ("CreateRenderProduct.outputs:renderProductPath", f"{name}.inputs:renderProductPath")
            )
            values.extend(
                [
                    (f"{name}.inputs:type", kind),
                    (f"{name}.inputs:topicName", topic),
                    (f"{name}.inputs:frameId", frame),
                    (f"{name}.inputs:nodeNamespace", ""),
                ]
            )
        try:
            self._edit(path, nodes, connects, values)
            _log(f"tank_isaac: graph {path}")
        except Exception as exc:
            _warn(f"tank_isaac: graph {path} failed: {exc}")

    def _joint_graph(self) -> None:
        if self.bundle is None:
            return
        target = articulation_root(self.world.stage, self.robot_prim)
        if not target:
            return
        bundle = self.bundle
        try:
            self._edit(
                "/Graph/TankJoints",
                [
                    ("OnTick", bundle["tick"]),
                    ("ReadSimTime", bundle["read_time"]),
                    ("PublishJoints", bundle["joints"]),
                ],
                [
                    ("OnTick.outputs:tick", "PublishJoints.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJoints.inputs:timeStamp"),
                ],
                [
                    ("PublishJoints.inputs:targetPrim", _target(target)),
                    ("PublishJoints.inputs:topicName", "/tank/joint_states"),
                ],
            )
            self.joints_ok = True
        except Exception as exc:
            _warn(f"tank_isaac: joint-state graph failed: {exc}")

    def _imu_graph(self) -> None:
        """PhysX IMU graph. Not used: the importer swings mpu_link, so the reading is not gravity."""
        link = find_prim(self.world.stage, "mpu_link")
        if not link:
            return
        prim_path = link + "/imu_sensor"
        sensor = None
        for importer in (
            "isaacsim.sensors.physics",
            "omni.isaac.sensor",
        ):
            try:
                module = __import__(importer, fromlist=["IMUSensor"])
                sensor = module.IMUSensor(prim_path=prim_path, name="tank_imu", frequency=50)
                break
            except Exception:
                sensor = None
        if sensor is None:
            _warn("tank_isaac: IMUSensor class not available")
            return
        self._imu = sensor
        bundle = self.bundle
        try:
            self._edit(
                "/Graph/TankImu",
                [
                    ("OnTick", bundle["tick"]),
                    ("ReadSimTime", bundle["read_time"]),
                    ("ReadImu", bundle["read_imu"]),
                    ("PublishImu", bundle["imu"]),
                ],
                [
                    ("OnTick.outputs:tick", "ReadImu.inputs:execIn"),
                    ("ReadImu.outputs:execOut", "PublishImu.inputs:execIn"),
                    ("ReadImu.outputs:angVel", "PublishImu.inputs:angularVelocity"),
                    ("ReadImu.outputs:linAcc", "PublishImu.inputs:linearAcceleration"),
                    ("ReadImu.outputs:orientation", "PublishImu.inputs:orientation"),
                    ("ReadSimTime.outputs:simulationTime", "PublishImu.inputs:timeStamp"),
                ],
                [
                    ("ReadImu.inputs:imuPrim", _target(prim_path)),
                    ("PublishImu.inputs:topicName", "/tank/imu"),
                    ("PublishImu.inputs:frameId", "mpu_link"),
                ],
            )
        except Exception as exc:
            _warn(f"tank_isaac: IMU graph failed: {exc}")

    def _init_articulation(self) -> None:
        Articulation = None
        for importer, name in (
            ("isaacsim.core.prims", "SingleArticulation"),
            ("omni.isaac.core.articulations", "Articulation"),
        ):
            try:
                Articulation = getattr(__import__(importer, fromlist=[name]), name)
                break
            except Exception:
                Articulation = None
        if Articulation is None:
            _warn("tank_isaac: Articulation API missing; drive disabled")
            return
        root = articulation_root(self.world.stage, self.robot_prim)
        candidates = [
            root,
            self.robot_prim,
            find_prim(self.world.stage, "base_link"),
            find_prim(self.world.stage, "base_footprint"),
        ]
        for path in candidates:
            if not path:
                continue
            try:
                art = Articulation(prim_path=path)
                art.initialize()
            except Exception as exc:
                _warn(f"tank_isaac: articulation {path} failed: {exc}")
                continue
            self._art = art
            names = []
            for attr in ("dof_names", "joint_names"):
                value = getattr(art, attr, None)
                if value:
                    names = list(value)
                    break
            if not names and hasattr(art, "get_dof_names"):
                try:
                    names = list(art.get_dof_names())
                except Exception:
                    names = []
            self._dof_names = names
            try:
                art.enable_gravity()
            except Exception as exc:
                _warn(f"tank_isaac: enable_gravity failed: {exc}")
            _log(f"tank_isaac: gravity on, velocity drive on {path} dofs={names}")
            return

    def _init_ros(self) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState

        try:
            if not rclpy.ok():
                rclpy.init()
        except Exception:
            pass
        self._node = rclpy.create_node("tank_isaac_drive")
        self._node.create_subscription(Twist, "/tank/cmd_vel_limited", self._on_twist, 10)
        self._node.create_subscription(Twist, "/pantilt/cmd_vel", self._on_pantilt, 10)
        if not self.clock_ok:
            self._publishers["clock"] = self._node.create_publisher(Clock, "/clock", 10)
        if not self.odom_ok:
            self._publishers["odom"] = self._node.create_publisher(Odometry, "/tank/odom_gt", 10)
        if not self.joints_ok:
            self._publishers["joints"] = self._node.create_publisher(
                JointState, "/tank/joint_states", 10
            )
        _log(
            "tank_isaac: drive listening on /tank/cmd_vel_limited "
            f"(clock_graph={self.clock_ok} odom_graph={self.odom_ok} joints_graph={self.joints_ok})"
        )

    def _on_twist(self, msg) -> None:
        self._twist = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _on_pantilt(self, msg) -> None:
        self._pan_dps = float(msg.angular.z)
        self._tilt_dps = float(msg.angular.y)
        self._last_pantilt = time.monotonic()

    def _apply_motion(self, dt: float) -> None:
        if self._art is None:
            return
        if time.monotonic() - self._last_pantilt > 0.25:
            self._pan_dps = 0.0
            self._tilt_dps = 0.0
        vx, vy, wz = self._twist
        # Pose is physics truth: /tank/odom_gt must show what PhysX really did.
        try:
            pos, quat = self._art.get_world_pose()
        except Exception:
            return
        w, x, y, zz = [float(v) for v in quat]
        yaw = math.atan2(2.0 * (w * zz + x * y), 1.0 - 2.0 * (y * y + zz * zz))
        self._pose = (float(pos[0]), float(pos[1]), float(pos[2]), yaw, (vx, vy, wz))
        self._pan = max(-PAN_LIMIT, min(PAN_LIMIT, self._pan + math.radians(self._pan_dps) * dt))
        self._tilt = limited_tilt(self._tilt + math.radians(self._tilt_dps) * dt)
        speeds = mecanum_wheel_speeds(vx, vy, wz)
        for index, speed in enumerate(speeds):
            self._wheel_pos[index] += speed * dt
        self._write_joints(speeds)

    def _write_joints(self, speeds) -> None:
        # Rewriting every articulation dof each frame gives the solver a jump
        # and makes the chassis drift or rise while idle. Only write when the
        # pan/tilt is actually commanded; wheels are visual only.
        if not self._dof_names:
            return
        if self._pan_dps == 0.0 and self._tilt_dps == 0.0:
            return
        count = len(self._dof_names)
        velocity = np.zeros(count)
        position = None
        try:
            position = np.array(self._art.get_joint_positions(), dtype=float)
        except Exception:
            position = np.zeros(count)
        if position.shape[0] != count:
            position = np.zeros(count)
        targets = {name: (self._wheel_pos[i], speeds[i]) for i, name in enumerate(WHEEL_JOINTS)}
        targets["pan_joint"] = (self._pan, math.radians(self._pan_dps))
        targets["tilt_joint"] = (self._tilt, math.radians(self._tilt_dps))
        for index, name in enumerate(self._dof_names):
            if name not in targets:
                continue
            # Wheel positions are left to the contact solver. Forcing them
            # each step lifts the chassis off the floor.
            if not name.startswith(("FL", "FR", "RL", "RR")):
                position[index] = targets[name][0]
            velocity[index] = targets[name][1]
        try:
            self._art.set_joint_positions(position)
            self._art.set_joint_velocities(velocity)
        except Exception:
            pass

    def _publish_fallbacks(self) -> None:
        if not self._publishers or self._node is None:
            return
        stamp = self._stamp()
        if "clock" in self._publishers:
            from rosgraph_msgs.msg import Clock
            msg = Clock()
            msg.clock = stamp
            self._publishers["clock"].publish(msg)
        pose = getattr(self, "_pose", None)
        if pose and "odom" in self._publishers:
            from nav_msgs.msg import Odometry
            nx, ny, nz, yaw, (vx, vy, wz) = pose
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = "odom"
            msg.child_frame_id = "base_footprint"
            msg.pose.pose.position.x = nx
            msg.pose.pose.position.y = ny
            msg.pose.pose.position.z = nz
            half = yaw * 0.5
            msg.pose.pose.orientation.z = math.sin(half)
            msg.pose.pose.orientation.w = math.cos(half)
            msg.twist.twist.linear.x = vx
            msg.twist.twist.linear.y = vy
            msg.twist.twist.angular.z = wz
            self._publishers["odom"].publish(msg)
        if "joints" in self._publishers:
            from sensor_msgs.msg import JointState
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = list(WHEEL_JOINTS) + ["pan_joint", "tilt_joint"]
            msg.position = list(self._wheel_pos) + [self._pan, self._tilt]
            speeds = mecanum_wheel_speeds(*self._twist)
            msg.velocity = list(speeds) + [
                math.radians(self._pan_dps),
                math.radians(self._tilt_dps),
            ]
            self._publishers["joints"].publish(msg)

    def _stamp(self):
        from builtin_interfaces.msg import Time
        current = 0.0
        getter = getattr(self.world, "current_time", None)
        if getter is not None:
            try:
                current = float(getter)
            except Exception:
                current = 0.0
        stamp = Time()
        stamp.sec = int(current)
        stamp.nanosec = int((current - stamp.sec) * 1e9)
        return stamp
