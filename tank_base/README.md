# tank_base

ROS 2 Humble mobile-base bringup (Mega + RealSense + optional visual odom):

- Mega (`firmware/omniwheel_slave`) → `/cmd_vel`, `/odom_wheel`, `/imu/data_raw`
- RealSense D415
- `odom_mux` → `/odom` + TF `odom → base_footprint` (sole TF publisher)
- optional `rgbd_odometry` → `/odom_vo`

## Firmware Mega

Sketch vendored from `~/omniwheel_slave` (not `odom_fusion/firmware/mega_drive`):

```
firmware/omniwheel_slave/   # sketch + frame/cobs
firmware/libraries/         # PinChangeInterrupt, Simple_MPU6050, Simple_Wire
```

```bash
# from package source
./flash_mega.sh
# or after install
ros2 run tank_base flash_mega.sh
# force port: PORT=/dev/ttyACM0 ./flash_mega.sh
```

Protocol: `VEL:` / `BIN:` / `LIMITS:` / `STOP` @ **115200**, DriveFrame **v3** COBS (pose \(X,Y,\psi\) intégrée sur le Mega).

## Launch

```bash
ros2 launch tank_base tank_base.launch.py
```

| Arg | Default | Values |
|-----|---------|--------|
| `mega` | `auto` | `auto\|true\|false` |
| `realsense` | `auto` | `auto\|true\|false` |
| `vo` | `false` | `true\|false` — `rgbd_odometry` |
| `odom` | `auto` | `auto\|wheels\|vo\|fuse` |
| `serial_port` | `auto` | path or `auto` |
| `publish_tf` | `true` | mux TF on/off |

```bash
# wheels only (default UI stack Base)
ros2 launch tank_base tank_base.launch.py vo:=false odom:=wheels

# VO only (no Mega)
ros2 launch tank_base tank_base.launch.py mega:=false vo:=true odom:=vo

# both, mux auto (fuse if VO fresh else wheels)
ros2 launch tank_base tank_base.launch.py vo:=true odom:=auto
```

UI: stack **Base** then stack **VO** (`vo.launch.py`) — same as `vo:=true` without restarting Mega/RS. Do not start both `vo:=true` and the VO stack (double `rgbd_odometry`).

VO needs **Viz** (`robot_state_publisher`) so `base_footprint` reaches the camera. `camera_link` comes from the URDF (`camera_link_joint`); `vo.launch.py` does not publish that TF.

Switch live:

```bash
ros2 topic pub --once /odom_mux/set_mode std_msgs/String "data: fuse"
# or
ros2 param set /odom_mux mode wheels
```

Optional sim-gate (bags / playback of `/odom_gt`):

```bash
ros2 param set /odom_mux gt_topic /odom_gt
# → /path/gt + /odom_gt_error [dx, dy, dyaw, dist]
```

## Topics

| Topic | Role |
|-------|------|
| `/cmd_vel` | Twist SI → Mega `VEL:` |
| `/odom_wheel` | Mega pose (Vx/Vy wheels + yaw IMU, **intégrée sur le Mega**), **no TF** |
| `/odom_vo` | `rgbd_odometry`, **no TF** |
| `/odom` | mux output — **only TF** `odom → base_footprint` |
| `/odom_source` | `wheels` / `vo` / `fuse` |
| `/path/wheel` `/path/vo` `/path/fused` | Foxglove 3D traces |
| `/imu/data_raw` | Mega MPU6050 DMP |
| `/camera/camera/color/image_raw` | RealSense |
| `/camera/camera/depth/image_rect_raw` | aligned depth |
| `/camera/camera/depth/color/points` | PointCloud2 (Neon, Orin) |

## Fuse (Mega + IMU + RealSense)

Already in-package — no need for `odom_fusion` ESKF for this path.

```
Mega DriveFrame v3 ──mega_bridge──► /odom_wheel  (pose Mega: Vx/Vy wheels + yaw IMU)
                                  └► /imu/data_raw
RealSense ──rgbd_odometry──► /odom_vo         (no TF)
                odom_mux ──► /odom + TF       (sole nav TF)
```

| Mode | Behaviour |
|------|-----------|
| `wheels` | pass-through `/odom_wheel` |
| `vo` | pass-through `/odom_vo` |
| `fuse` | body `vx/vy` = α·VO + (1-α)·wheels (α=`alpha_vo_fresh` if VO fresh else 0); **yaw from Mega IMU** (`/odom_wheel`) |
| `auto` | fuse if both fresh, else the live source |

Workflow:

```bash
# 1) Mega + RS
ros2 launch tank_base tank_base.launch.py vo:=false odom:=wheels
# 2) Viz (RSP) — required for VO TF chain
ros2 launch tank_viz viz.launch.py mode:=real static_base:=false rviz:=false
# 3) VO
ros2 launch tank_base vo.launch.py
# or one-shot:
ros2 launch tank_base tank_base.launch.py vo:=true odom:=auto

# compare
ros2 topic echo /odom_source
# Foxglove: /path/wheel /path/vo /path/fused
ros2 topic pub --once /odom_mux/set_mode std_msgs/msg/String "{data: fuse}"
```

Tune: `config/odom_mux.yaml` (`alpha_vo_fresh`, `vo_fresh_dt`).  
Not ported: `odom_fusion` ESP32 ESKF (`fusion_node.py`) — Mega MPU on the same DriveFrame is enough for yaw.

## Odom model (wheels)

- Body `Vx`/`Vy` from wheel FK on Mega
- Yaw from IMU quaternion; `twist.angular.z` from gyro Z
- Integration **on Mega** @ 100 Hz → `odom_x` / `odom_y` / `yaw_rad` in DriveFrame v3
- `mega_bridge` republishes pose as-is on `/odom_wheel`
