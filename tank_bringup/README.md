# tank_bringup

Unified entry: `mode:=real|sim`. The simulation backend is selected with
`sim_backend:=gazebo|isaac`.

## Run

### Real (Orin, Humble)

```bash
source /opt/ros/humble/setup.bash
source ~/tank_ws/install/setup.bash
export ROS_DOMAIN_ID=7          # never reuse this ID on a Jazzy PC
ros2 launch tank_bringup bringup.launch.py mode:=real
```

Equivalent pieces: `tank_base` + `tank_pantilt` + `tank_viz mode:=real`.  
Cartographie : `slam:=true` (package `tank_slam`, TF `map→odom` + `/grid_map`).

### Sim (PC, Jazzy + Gazebo Harmonic)

```bash
source /opt/ros/jazzy/setup.bash
source ~/tank_ws/install/setup.bash
export ROS_DOMAIN_ID=42         # ≠ Orin Humble domain
ros2 launch tank_bringup bringup.launch.py mode:=sim
# Isaac Sim 5.0 local backend (Ubuntu 22.04/Humble)
ros2 launch tank_bringup bringup.launch.py mode:=sim sim_backend:=isaac
```

### Replay (Humble, même distro que le bag)

```bash
source /opt/ros/humble/setup.bash
source ~/tank_ws/install/setup.bash
ros2 launch tank_bringup bringup.launch.py mode:=replay bag:=~/tank_bags/<bag> rate:=1.0 slam:=true odom:=wheels
```

Le bag est joué avec `--clock`. Les images compressées redeviennent brutes, le nuage est recalculé, `tank_slam` relance RTAB-Map. Foxglove écoute sur le port 8765 (layout `tank_viz/foxglove/layouts/replay.json`). Si `depth_image_proc`, `rtabmap_slam` ou `foxglove_bridge` ne sont pas installés, le launch le signale et continue.

Equivalent Gazebo stack: `tank_sim_gazebo sim.launch.py rviz:=false` + `tank_viz mode:=sim rsp:=false`.

Direct sim (no viz twin): `ros2 launch tank_sim_gazebo sim.launch.py`

## Nav contract (same names both modes)

| Interface | Topic / TF |
|-----------|------------|
| base cmd | `/cmd_vel` |
| nav odom + TF | `/odom`, TF `odom → base_footprint` |
| IMU | `/imu/data_raw` (`mpu_link`; sim = GT-derived mock) |
| RealSense | `/camera/camera/color/image_raw`, `.../depth/image_rect_raw` |
| CSI | `/csi_cam/image_raw` |
| pantilt | `/pantilt/cmd_vel`, `/pantilt/joint_trajectory`, `/pantilt/joint_states`, `/pantilt/home`, `/pantilt/stop` |

See `config/contracts.yaml`.

A nav node must **not** check `mode`. Use `/odom_gt` and `/odom_gt_error` only for sim regression (gate before path following).

## Isolation

Humble ↮ Jazzy on the same `ROS_DOMAIN_ID` → Fast DDS `sequence size exceeds remaining buffer`.

| Machine | Distro | Suggested `ROS_DOMAIN_ID` |
|---------|--------|---------------------------|
| Orin | Humble | 7 |
| PC sim | Jazzy | 42 |

## What still differs

- Gazebo IMU is derived from `/odom_gt`, not a Mega MPU / Gazebo IMU plugin
- Gazebo `/odom_wheel` is rewritten GT (perfect holonomic), not Mega FK
- Camera resolution: real D415 640×480@15 vs Gazebo 848×480@30. Isaac uses 640×480
- Gazebo `rtabmap:=true` (sim default): VO owns `/odom`+TF; GT stays on `/odom_gt`
- Gazebo `rtabmap:=false`: GT fills `/odom`+TF so nav still has a pose
- Isaac: `odom_mux` owns `/odom`+TF, `/odom_wheel` is noisy ground truth, `/slam_gt_error` compares SLAM to GT
- Hardware (Mega/ESP/RealSense/CSI) is **not** required to validate this package

## Args

| Arg | Default | Modes |
|-----|---------|-------|
| `mode` | `real` | `real`, `sim`, `replay` |
| `viz` / `rviz` | `true` | both |
| `ros_domain_id` | inherit | both |
| `mega` `realsense` `vo` `odom` | tank_base defaults | real |
| `slam` `slam_delete_db` | empty (= off on real, on for replay) / `true` | real includes `tank_slam` without a second mux |
| `gui` `rtabmap` `world` `drive` | sim.launch defaults | sim |
| `drive_enable` | `true` | real. `false` = Mega read-only (radio) |
| `bag` / `rate` / `start_offset` | empty / 1.0 / 0 | replay |
