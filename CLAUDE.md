# CLAUDE.md

## What this is

Code for "Dynamic Control Barrier Function-based Model Predictive Control to Safety-Critical
Obstacle-Avoidance of Mobile Robot" (MPC-D-CBF, ICRA 2023, arXiv 2209.08539). A Clearpath Jackal
in Gazebo drives along a straight global path from (-10,0) to (9,0) among 8 cylinders (4 of them
moving). A 3D lidar (HDL-32E plugin) feeds a local elevation/grid map; obstacles are clustered
(DBSCAN), fitted with ellipses, tracked/predicted with a Kalman filter, and the predicted ellipses
over the horizon enter an MPC (CasADi + IPOPT) as discrete-time dynamic CBF constraints
`h(x_{k+1}) >= (1 - gamma) h(x_k)`.

ROS 1 Noetic catkin packages (all at repo root, no top-level workspace):

| package | role |
|---|---|
| `scene` | Gazebo world (`worlds/world.world`), `dynamic.launch` (sim + robot + perception + rviz), `movetest_node` (moves cylinders via `/gazebo/set_model_state` while `/cmd_move` is true), `getrobot_pose` (`/base_pose_ground_truth` -> TF `world`->`base_link`) |
| `jackal/jackal_description`, `jackal/jackal_control` | vendored Jackal URDF (modified: HDL-32E on `base_link`, topic `/velodyne_points`, p3d ground truth) and controllers |
| `local_map` | `local_map_pub`: lidar -> grid_map -> DBSCAN clusters -> ellipses on `/local_map_pub/for_obs_track` |
| `obs_param` | `obs_kf`: Kalman tracking, publishes 25-step predicted ellipses on `/obs_predict_pub` (5 floats each: x, y, a, b, theta) |
| `global_path_publisher` | straight `/global_path` |
| `local_planner` | `scripts/local_planner.py` (the paper's MPC-D-CBF, N=25, T=0.1, gamma=0.3, safe_dist=0.5) -> `/local_plan`; `scripts/controller.py` -> `/cmd_vel` and `/curr_state` |

## Build / run (native)

Noetic + Gazebo 11, plus velodyne_description/gazebo_plugins, hector_gazebo_plugins,
gazebo_ros_control, diff_drive/joint_state controllers, twist_mux, interactive_marker_twist_server,
grid_map, rviz_visual_tools, pcl_ros, CGAL, the Jackal accessory description packages
(sick_tim, lms1xx, pointgrey/flir camera description, cpr_onav_description) and `pip install casadi`.
Put the repo in a catkin `src/`, `catkin_make`, then:

```
roslaunch scene dynamic.launch            # Gazebo (headless gzserver) + rviz
roslaunch local_planner local_planner.launch
```

`jackal/jackal_description/scripts/env_run` is not executable in git: `chmod +x` it.

## Docker (replication)

Files added (untracked): `Dockerfile`, `docker/entrypoint.sh`, `docker/run_demo.sh`,
`docker/patches/km_nan_guard.sh` (build-time fix, applied to the in-image copy: non-finite ellipse
distances made `HungarianAlgorithm::step5` loop forever, freezing `local_map_pub` in ~1/3 of runs),
`docker/osrr_demo/` (small catkin package: `launch/demo.launch` = dynamic.launch + local_planner.launch
without rviz; `scripts/monitor.py` = goal / clearance / obstacle-tracking checker).

```
docker build --progress=plain -t osrr/jianzhuozhuthu__mpc-d-cbf:demo .
docker run --rm --name osrr_mpcdcbf -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=92 osrr/jianzhuozhuthu__mpc-d-cbf:demo
```

Prints per-cylinder minimum distance, goal reach time and `[demo] RESULT: PASS|FAIL`
(PASS = goal reached within `DEMO_TIMEOUT` sim seconds, default 150, no contact with any cylinder,
and obstacles actually tracked). CPU only (~1 min wall). `Infeasible Solution` log lines from the
planner are normal (it falls back to the shifted previous solution).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/jianzhuozhuthu__mpc-d-cbf:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/jianzhuozhuthu__mpc-d-cbf:demo osrr/jianzhuozhuthu__mpc-d-cbf:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
