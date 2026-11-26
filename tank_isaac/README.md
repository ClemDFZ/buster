# tank_isaac

Isaac Sim backend for the Buster Tank, installed beside `tank_base`,
`tank_pantilt` and `tank_sim` in the Buster ROS 2 workspace.

The package owns the Isaac entry point and ROS-side contract adapter. Isaac Sim
is launched with its Python 3.11 runtime; Humble nodes remain external Python
3.10 processes. The default ROS domain is 43.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch tank_isaac sim.launch.py profile:=mapping view:=webrtc
```

`profile` is `ground_truth`, `mapping`, or `localization`. Isaac Sim 5.0 is
expected at `~/isaacsim`; override it with `ISAAC_SIM_PYTHON`. Set
`TANK_ISAAC_ROBOT_USD` for a cached import, or `TANK_ISAAC_URDF` to import the
shared `tank_description/urdf/tank.urdf`, and use `stage:=/path/to/scene.usd`
for a generated environment.

The package deliberately keeps generated USD, maps, weights and benchmark
results outside the source tree. See `assets/README.md`.

Sensors are published on the real topic names (RealSense 640x480, CSI,
`/tank/joint_states`). `/tank/odom_gt` comes from the kinematic drive, not from
PhysX finite differences. The URDF importer swings `mpu_link`, so
`isaac_ros_bridge` synthesizes `/imu/data_raw` (gravity plus the commanded yaw
rate, plus noise) instead of reading a PhysX IMU. `/odom` stays with `odom_mux`.
The Isaac viewport is the simulated scene; Foxglove (port 8765, layout
`sim.json`) is the scene SLAM sees, with `/path/gt` and `/slam_gt_error` on top.
Set `foxglove:=false` to skip the bridge. The simulator process drops
`/opt/ros` from `PYTHONPATH` so Isaac's Python 3.11 rclpy is used; the bridge
node keeps the system Humble interpreter.
