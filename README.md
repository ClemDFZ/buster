# tank_ws/src — contexte rapide

État pour agents : [`AGENTS.md`](AGENTS.md), journal [`PROGRESS.md`](PROGRESS.md),
suites [`FOLLOWUPS.md`](FOLLOWUPS.md). Travail en cours : **Isaac Sim** (`tank_isaac`).

Workspace ROS 2 du tank mecanum. **Orin = Humble** ; sim Gazebo = **Jazzy** (PC Ubuntu 24).

| Package | Machine | Rôle |
|---------|---------|------|
| [`tank_base`](tank_base/) | Orin | Base mobile : Mega + odom roues/IMU + RealSense |
| [`tank_slam`](tank_slam/) | Orin | Cartographie RGB-D (rtabmap) : `/grid_map` + TF `map→odom` |
| [`tank_pantilt`](tank_pantilt/) | Orin | Tourelle : ESP pan/tilt + CSI |
| [`tank_description`](tank_description/) | Orin + PC | URDF + meshes + `rviz/tank.rviz` (source unique) |
| [`tank_viz`](tank_viz/) | Orin + PC | Jumeau numérique RViz (`mode:=real\|sim`) |
| [`tank_vlm`](tank_vlm/) | Orin | CSI → Qwen3-VL-2B in-package → `/vlm/*` |
| [`tank_track`](tank_track/) | Orin | Action TrackTarget : explore + VLM + OSTrack → pantilt |
| [`tank_ui`](tank_ui/) | Orin | Panneau web `:8766` (ROS / pantilt / tracking) |
| [`tank_sim`](tank_sim/) | PC | Simu Gazebo Harmonic + bridge + adapters contrat nav/pantilt |
| [`tank_isaac`](tank_isaac/) | PC Humble | Isaac Sim 5.0 : capteurs du contrat, odom roues bruitée, RTAB-Map via `tank_slam` |
| [`tank_record`](tank_record/) | Orin | Enregistrement MCAP (radio, Mega en lecture seule) |
| [`tank_replay`](tank_replay/) | PC Humble | Rejeu `--clock`, décompression, nuage, SLAM |
| [`tank_slam`](tank_slam/) | Orin + PC Humble | RTAB-Map + `odom_mux` partagés (réel, rejeu, Isaac) |
| [`tank_bringup`](tank_bringup/) | Orin + PC | Launch `mode:=real\|sim\|replay` |

Packages **standalone** : base ⟂ pantilt ⟂ vlm (pas de dépendance croisée).  
`tank_viz` → `tank_description` ; `tank_sim_gazebo` → `tank_description`.  
`tank_bringup` = launch only (`mode:=real|sim|replay`) — ne dépend pas des deux stacks à la fois.

---

## Architecture

```
┌──────────────────────────── Orin (Humble) ────────────────────────────┐
│  tank_base                          tank_pantilt                       │
│  mega_bridge ↔ Mega USB             pantilt_bridge ↔ ESP USB           │
│  /cmd_vel /odom /imu                /pantilt/*                         │
│  realsense → /camera/...            csi_* → /csi_cam/image_raw         │
│                                                                        │
│  tank_viz : aggregator → /joint_states → RSP + ghost + markers + RViz │
│  tank_vlm : /csi_cam → Qwen3-VL-2B (in-pkg models+venv) → /vlm/*         │
│  tank_track : Action /vlm/track_target → explore+OSTrack → cmd_vel      │
│  tank_ui : :8766 panneau ROS / pantilt / tracking                      │
│  tank_slam : rtabmap → /grid_map + TF map→odom (Foxglove)               │
│  tank_description : urdf/tank.urdf + meshes                            │
└────────────────────────────────────────────────────────────────────────┘
         hors ROS (backends) : omniwheel_slave
         (VLM+track = packages ROS ; pantilt_slave = référence legacy)

┌──────────────────────────── PC (Jazzy) ───────────────────────────────┐
│  tank_sim / tank_sim_gazebo : gz-sim + ros_gz + pantilt/nav contract adapters  │
│  tank_viz mode:=sim rsp:=false (+ même tank_description)                       │
│  tank_bringup mode:=sim                                                        │
└────────────────────────────────────────────────────────────────────────┘
```

**Humble ↮ Jazzy** sur le même `ROS_DOMAIN_ID` → spam `sequence size exceeds remaining buffer`.  
**Jamais le même domain** : Orin Humble `ROS_DOMAIN_ID=7`, PC Jazzy sim `=42`.  
Viz remote sans xpra : **Foxglove** sur Orin, ou RViz **Humble** sur le PC.

---

## Bringup unique (`tank_bringup`)

```bash
# Orin (Humble)
export ROS_DOMAIN_ID=7
ros2 launch tank_bringup bringup.launch.py mode:=real

# PC (Jazzy + Gazebo)
export ROS_DOMAIN_ID=42
ros2 launch tank_bringup bringup.launch.py mode:=sim
```

Contrat nav (identiques) : `/cmd_vel`, `/odom` + TF `odom→base_footprint`, `/imu/data_raw`,
caméras RealSense/CSI, `/pantilt/*`. Détail : [`tank_bringup/README.md`](tank_bringup/README.md).

---

## tank_base

- Firmware Mega : [`tank_base/firmware/omniwheel_slave`](tank_base/firmware/omniwheel_slave/) (`VEL:` + DriveFrame COBS `BIN:`) — `./flash_mega.sh`
- Launch : `ros2 launch tank_base tank_base.launch.py` (`mega`/`realsense` = `auto`)
- Node seul : `ros2 run tank_base mega_bridge`
- Topics : `/cmd_vel`, `/odom`, `/odom_wheel` (pose Mega v3), `/imu/data_raw`, TF `odom→base_footprint`
- `drive_enable:=false` : pont en lecture seule (pas de `VEL` ni `STOP`), pour enregistrer un pilotage radio

## tank_slam

- Launch : `ros2 launch tank_slam slam.launch.py start_odom_mux:=false start_vo:=false rsp:=false` (après Base + Viz ; la VO est le stack séparé)
- Prior odom : `/odom` mux (arg `odom_topic:=/odom_vo` pour VO seule)
- Sortie : `/grid_map` + TF `map→odom` — **pas** `odom→base_footprint`
- Foxglove : importer `tank_slam/foxglove/tank_slam.json` (3D frame `map`)
- UI : stack **SLAM**

## tank_pantilt

- Firmware ESP : `tank_pantilt/firmware/pantilt_state_machine/` + `./flash_esp.sh` (ESP32 classique, **pas** S3)
- Tracking/VLM : packages `tank_vlm` + `tank_track` (ne pas double-ouvrir le port ESP avec pantilt_slave)
- Launch : `ros2 launch tank_pantilt pantilt.launch.py`
- Nodes : `pantilt_bridge`, `csi_argus`, `csi_republish`
- Topics : `/pantilt/joint_states`, `/pantilt/cmd_vel` (`angular.z`=pan_dps, `y`=tilt_dps), `/csi_cam/image_raw`
- Services : `/pantilt/home`, `/pantilt/stop`
- UI web : voir **`tank_ui`** (`:8766`)

## tank_ui

- Launch : `ros2 launch tank_ui ui.launch.py` → **http://\<orin-ip\>:8766/**
- Onglets : ROS (start/stop stacks + status nodes), Pantilt, Tracking
- Tracking : ActionClient `/vlm/track_target` + `/track/motion_enable` + `/track/sweep_enable` + `/track/pid`

## tank_description / tank_viz

- URDF partagé : `tank_description/urdf/tank.urdf` (généré via `tank_sim/tools/urdf_postprocess.py --profile viz`)
- Viz réel (pantilt seul) :

```bash
ros2 launch tank_pantilt pantilt.launch.py
ros2 launch tank_viz viz.launch.py mode:=real static_base:=true
```

- Viz sim (PC) : `ros2 launch tank_viz viz.launch.py mode:=sim rsp:=false`

## tank_vlm

- Standalone : Qwen3-VL-2B **dans** `tank_vlm/models/` + `.venv` (pas `~/vlm-server`)
- Setup : `bash scripts/fetch_models.sh && bash scripts/setup_venv.sh`
- Launch : `ros2 launch tank_vlm vlm.launch.py`
- Sub `/csi_cam/image_raw` ; pub `/vlm/detections` / `/vlm/annotated`
- Trigger : `ros2 topic pub --once /vlm/target std_msgs/msg/String "{data: 'bottle'}"`
- Sync : `ros2 service call /vlm/detect_label tank_vlm_interfaces/srv/Detect "{label: 'bottle'}"`

## tank_track

- Setup : `bash scripts/fetch_ostrack.sh && bash scripts/setup_venv.sh`
- Launch : `ros2 launch tank_track track.launch.py` (après pantilt + vlm)
- Action : `/vlm/track_target` — explore pan + detect VLM → OSTrack → `/pantilt/cmd_vel`

```bash
ros2 action send_goal /vlm/track_target tank_track_interfaces/action/TrackTarget \
  "{target: 'bottle', do_home: false}" --feedback
```

## tank_sim

- Package `tank_sim_gazebo` (Jazzy + Gazebo Harmonic)
- Meshes : `package://tank_description/meshes/` (dépendance `tank_description`)
- `urdf_export/` : export SolidWorks brut
- `tools/urdf_postprocess.py` → URDF sim (`--profile gz`) + viz (`--profile viz`)
- `web/` : viewer Three.js joints (sans ROS)
- Launch PC : `ros2 launch tank_bringup bringup.launch.py mode:=sim`
  (ou `ros2 launch tank_sim_gazebo sim.launch.py`)

## tank_isaac

Backend Isaac Sim local au PC Ubuntu 22.04/Humble, partageant
`tank_description` et le contrat ROS du tank :

```bash
ros2 launch tank_isaac sim.launch.py profile:=mapping view:=webrtc
ros2 launch tank_bringup bringup.launch.py mode:=sim sim_backend:=isaac
```

`ground_truth` sert au diagnostic, `mapping` à RTAB-Map et `localization` au
rechargement d'une carte. Le domaine par défaut est 43 ; les USD, cartes et
poids sont conservés hors du dépôt.

Isaac publie le contrat capteurs (RealSense 640x480, CSI 1280x720, `/tank/odom_gt`
cinématique). `isaac_ros_bridge` en fait une Mega simulée (`/odom_wheel` bruitée,
`/imu/data_raw` synthétisée : gravité + lacet commandé) et ne publie pas la
vérité terrain sur `/odom`. Foxglove (`foxglove_local.yaml`,
layout `tank_viz/foxglove/layouts/sim.json`) montre la scène SLAM à côté du viewport.

## Enregistrement et rejeu

```bash
# Orin — une fois : bash src/scripts/orin_setup.sh
# puis : http://<orin>:8766  onglet Record
# (arrête Base et Pantilt s'ils tournent, relance la Mega en lecture seule, CSI, RealSense, bag)
ros2 launch tank_record record.launch.py label:=loop_a

# PC Humble — même ROS_DISTRO que l'enregistrement
ros2 launch tank_bringup bringup.launch.py mode:=replay bag:=~/tank_bags/<bag>
```

Le sac est en MCAP si `ros-humble-rosbag2-storage-mcap` est installé, sinon sqlite3.
Le profil `default` compresse CSI et couleur en JPEG et la profondeur en PNG.
`/odom`, la TF odométrique et le nuage ne sont pas dans le bag : le rejeu les reconstruit
(`odom_mux`, `depth_image_proc`, `tank_slam`). Layout Foxglove : `foxglove/layouts/replay.json`.
Paquets du PC de rejeu, absents ici au moment de l'intégration :
`ros-humble-rosbag2-storage-mcap`, `ros-humble-depth-image-proc`,
`ros-humble-foxglove-bridge`, `ros-humble-rtabmap-ros`.
Sans eux le launch continue (sqlite3, pas de nuage, SLAM et viewer ignorés).

---

## Build / source (Orin)

ROS Humble est déjà sur la cible. Depuis le workspace (`~/tank_ws`, parent de ce dépôt) :

```bash
git -C src pull
bash src/scripts/orin_setup.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7   # Humble/Orin only — PC Jazzy sim must use another ID (42)
# Fast DDS sans SHM (Jetson) :
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_no_shm.xml
ros2 launch tank_ui ui.launch.py
# http://<orin-ip>:8766  → onglet Record
```

`orin_setup.sh --service` installe un service utilisateur `tank-ui` (pas de sudo).
Le script apt installe MCAP, `ros2 bag`, topic_tools et les plugins image_transport, puis
`colcon build --symlink-install --packages-up-to tank_ui`.

## Repos hors workspace (liés)

| Path | Lien |
|------|------|
| [`tank_base/firmware`](tank_base/firmware/) | Mega sketch + libs (vendored from omniwheel_slave) |
| `~/omniwheel_slave` | Drive Mega legacy (teleop Python) — sketch now in tank_base |
| `~/odom_fusion` | Fusion IMU ESP32 + VO/rtabmap (phase 2) |
| `~/pantilt_slave` | Tracking CSI + VLM + UI |
| `~/vlm-server` | Qwen detect :8200 |
| `~/slam-bench` | RTAB-Map / RealSense launches |

## Hors scope actuel

- Fusion VO + wheel odom live sur Orin (mux existe ; gate sim `/odom_gt` d’abord)
- Gazebo sur Orin (8 Go trop juste ; sim reste PC)
- Confirmer sur le firmware Mega que la radio garde la main quand le port série ne reçoit ni `VEL` ni `STOP` (`drive_enable:=false`)
- Validation hardware Mega/ESP — optionnelle, pas un gate de ce PR
