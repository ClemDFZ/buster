# tank_slam

Pipeline RTAB-Map partagé (réel, replay, Isaac) : `odom_mux` optionnel, `rgbd_odometry` sur `/odom_vo`, `rtabmap` sur `/odom`.

`rtabmap` publie `/grid_map` et la TF `map → odom`. `odom_mux` reste le seul publisher de `/odom` et de `odom → base_footprint`.

## Réel (Orin)

Base et Viz tournent déjà (`odom_mux`, `robot_state_publisher`, arbre caméra dans l'URDF). Le stack UI **SLAM** lance :

```bash
ros2 launch tank_slam slam.launch.py \
  start_odom_mux:=false start_vo:=false rsp:=false delete_db:=true
```

`start_vo:=false` évite un second `rgbd_odometry` quand le stack **VO** est déjà là. `delete_db:=true` repart d'une carte vide.

## Replay / Isaac

Le défaut démarre mux + VO + rtabmap (`start_odom_mux:=true`, `start_vo:=true`). `odom_source` choisit le mode du mux (`wheels|vo|fuse|auto`).

## Foxglove

Layout réel : `tank_slam/foxglove/tank_slam.json` (installé dans `share/tank_slam/foxglove/`). Frame 3D `map`, grille `/grid_map`.

Replay / sim : `tank_viz/foxglove/layouts/`.
