---
venue: ICRA
year: 2025
repo: Bottle101__Air-FAR
url: https://github.com/Bottle101/Air-FAR
commit: a45100a
paper: "Air-FAR: Fast and Adaptable Routing for Aerial Navigation in Large-Scale Complex Unknown Environments"
languages: C++, Python (harness)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/demo.launch, docker/run_demo.sh, docker/fetch_map.sh, docker/patches/contour_graph_knn_guard.patch, docker/airfar_demo/ (map_lidar_sim.py, demo_runner.py), docker/grid_reference_path.py, docker/Dockerfile.unity, docker/demo_unity.launch, docker/run_demo_unity.sh
base_image: osrf/ros:noetic-desktop-full (GPU variant docker/Dockerfile.unity is layered on the CPU image)
gpu_required: optional (GPU variant runs the upstream Unity factory simulator on the RTX 3090 through Xvfb + VirtualGL/EGL; the default CPU image replaces it with a map-based lidar simulator)
data: downloaded (factory Unity env zip 436 MB from the authors' Google Drive; CPU image keeps only map.ply 29 MB, GPU image also the Unity player ~0.8 GB; both baked into the images)
demo: Air-FAR + Aerial Autonomy Dev Env (vehicle kinematics, local planner, terrain analysis) in the paper's Factory env, lidar rendered by the upstream Unity simulator on the GPU (or a CPU map-based lidar); fly to a 110 m goal in unknown space, print timing/path-length and RESULT
run_command: docker build --progress=plain -t osrr/bottle101__air-far:demo . && docker build --progress=plain -f docker/Dockerfile.unity -t osrr/bottle101__air-far:unity . && docker run --rm --name osrr_airfar_unity --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/bottle101__air-far:unity
result: success
result_detail: "Factory, upstream Unity simulator on the RTX 3090 (headless, VirtualGL/EGL): default 110 m goal reached (148.6 m flown, path search 0.77 ms mean, V-graph update 164 ms mean); 3-goal ~860 m mission 2/2 PASS with the teleop back-off recovery (path search 4.2-7.1 ms mean, under 10 ms max on the 283 m legs; V-graph update 280-474 ms with Unity sharing 3 CPUs; paper 15.5 ms and 153.6 ms). Without the back-off the drone deadlocked in 3 of 5 Unity runs and 2 of 2 CPU missions; CPU missions with it 2/2 PASS (1046 and 953 m), 0 collisions in all runs."
fixes: "built only the needed dev-env packages (whitelist) and skipped waypoint_rviz_plugin (needs multi_map_server); replaced Unity lidar with map.ply-based scan simulator (CPU image); passed /registered_scan to the outdoor local planner (its default is a depth-camera topic); sent the RViz Goalpoint3D /joy message to enable autonomy mode; patched an OpenCV flann knnSearch abort (k > contour nodes) in contour_graph.cpp; headless launch without RViz; ROS master on port 11549; GPU variant: Unity player under Xvfb with vglrun -d egl, python-is-python3 for ROS-TCP-Endpoint (#!/usr/bin/env python); stall recovery by a 1.5 s manual /joy back-off (local-planner/Air-FAR deadlock)"
image_size: 4.9 GB (CPU), 5.7 GB (GPU/Unity)
build_minutes: 5 (CPU) + 2 (Unity layer)
work_minutes: 255
date: "2026-12-10"
---

## Summary

Air-FAR does not need the Unity renderer itself. The planner only consumes `/state_estimation`, a
registered scan, and the terrain maps produced by the dev environment's `terrain_analysis[_ext]`.
Unity only renders the lidar. Each Unity environment download also contains the prior point-cloud
map (`map.ply`). I therefore built the Aerial Autonomy Development Environment's CPU parts
(vehicle_simulator kinematics in `unity` mode, local_planner and pathFollower, terrain_analysis
and terrain_analysis_ext) and replaced the Unity lidar with a small simulator
(`map_lidar_sim.py`). It takes the map points within 30 m, bins them over 360 deg x +-60 deg in
0.5/1 deg bins, and keeps the nearest point per bin as a z-buffer occlusion approximation. It
publishes at 5 Hz and also reports collisions.

In the paper's Factory environment (300 x 300 m), Air-FAR builds its 3D V-graph online, plans,
and flies the drone to goals in unknown space without collisions:
- **Path search time** stays in the low milliseconds, well under the paper's "<20-30 ms for >300 m paths".
- **V-graph update time** on the 310 m legs (154-192 ms mean) is close to the paper's 153.6 ms for Factory.
- **Flown distance** on the reached legs is about 1-5 % above a grid shortest-path reference on the
  full map. That reference is my own (`grid_reference_path.py`, standing in for the paper's A*).
- **Not compared:** the baseline planners (A*, RRT*, BIT*, FAR, Ego-Planner). They are not in the
  repository.

In the first run (2026-12-06) the long multi-goal mission was not reliable: in 2 of 3 runs the
drone stopped for good, and the result was `partial`.

**Rerun (2026-12-10), now `success`.** The upstream Unity simulator now runs headless on the GPU
(`docker/Dockerfile.unity`: Xvfb + VirtualGL with the EGL back end, the player renders on the RTX
3090). Air-FAR reaches the default goal and completes the 3-goal ~860 m Factory mission with the
Unity lidar. The timings agree with the CPU image, and path search is again well under the
paper's figures.
- **Stalls are not a CPU-simulator artifact.** The same deadlock happens with the Unity lidar: in
  3 of 5 Unity runs and in both CPU missions without recovery. Air-FAR's waypoint lies 0.5-1.5 m
  from an obstacle, usually above or below its edge. Every local-planner path in the +-40 deg
  forward cone is blocked. The path follower only turns in place while the waypoint is more than
  10 deg off heading, so it stops at about 10 deg. The vehicle never moves, so Air-FAR never replans.
- **Recovery.** A 1.5 s manual back-off through `/joy` (what an operator would do with the dev
  environment's virtual joystick) frees the drone every time. With it, all 4 recovery-mode missions
  passed (2 Unity, 2 CPU), with 0 collisions. The back-off is now the default stall recovery and
  is counted in the output.
- **Why `success`.** The reason for `partial` (missions stalling with nothing to recover them) is
  understood and worked around, and the GPU path the paper used now runs. The workaround is a
  teleop intervention: fully autonomous long missions still deadlock in about half the runs.

## Repository

- `src/airfar_planner`: the planner (C++, PCL, OpenCV). Configs `default.yaml` and `outdoor.yaml`.
- `src/graph_decoder`, `*_msg`, and the RViz plugins `waypoint_rviz_plugin` and `teleop_rviz_plugin`.
- The upstream run needs `Bottle101/aerial_autonomy_development_environment` (branch noetic) and
  a Unity binary per environment (factory, village, urban_city, town, old_town,
  office_building_1/2) from a Google Drive folder. The README launches RViz and expects goals to be
  clicked with the Goalpoint3D tool.
- No Dockerfile, no tests, no benchmark scripts. The comparison planners from the paper are not included.

## Steps

1. Read the README and code. The planner inputs are `/odom_world`, `/scan_cloud`, `/terrain_cloud`
   (`/terrain_map_ext`, which drives the mapping loop), `/goal` and `/joy`. Its timers are published
   on `/far_planning_time` (graph search) and `/far_mapping_time` (V-graph update). Nothing in the
   planner depends on Unity.
2. Found the environment repo (the Bottle101 fork has `system_unity.launch`). Its
   `download_environments.sh` fetches the Gazebo office models only (146 MB, no maps). The Unity
   environments are in a Google Drive folder. I listed it with `gdown --json`. `factory.zip` is
   436 MB and contains `factory/map.ply` (1.08 M points, 29 MB) plus the Unity binary. I also
   downloaded the map.ply of the 6 other environments into scratch, but did not use them.
3. Wrote the Dockerfile: noetic-desktop-full; the factory map is fetched with gdown and only
   map.ply is kept; the dev environment is pinned at f9e14e4 with a package whitelist; Air-FAR is
   built with `waypoint_rviz_plugin` blacklisted (it needs `multi_map_server`, which is not
   available in noetic). All builds use `-j3`. The demo harness lives in `docker/`.
4. First run: the drone never moved. There were two causes:
   - `local_planner_outdoor.launch` defaults `depthCloudTopic` to `/rgbd_camera/depth/points`.
     `system_unity.launch` overrides it, so I pass `/registered_scan` explicitly.
   - The local planner starts with `joyFwd=0`. The RViz Goalpoint3D tool also publishes a `/joy`
     message (axes[2]=-1, axes[4]=1) that switches the planner to autonomy mode, so the runner now
     sends the same message.
5. Next run: the drone flew 30 m, then `airfar_planner` aborted:
   `OpenCV(4.2.0) miniflann.cpp:487: (-215:Assertion failed) (size_t)knn <= index_->size() in function 'runKnnSearch_'`.
   `ContourGraph::BuildKDTreeOnContourGraph` keeps a stale index, or builds one with fewer nodes
   than `KDTree_neighbor_size`=2, and `SearchKNN` then calls knnSearch on it. I added a two-line
   guard as `docker/patches/contour_graph_knn_guard.patch`. It is applied with `git apply` inside
   the image; upstream files are untouched.
6. Default demo (110 m goal) then PASSED.
7. Long mission (start -> (-130,-120,3) -> (100,47,3) -> (-130,-120,3)). The middle legs are
   282 m straight-line and 310 m on the grid reference, comparable to the paper's 323 m Factory
   reference path.
   - With the repo's `default.yaml` (robot_dim 1.6 m), the drone stopped at (-88.7,-121.2,7.9),
     1.1 m from a wall. The local planner `/path` had 1 pose (no free path). Air-FAR logged
     "Wait for robot to move" and never replanned.
   - With `outdoor.yaml`, which the README recommends for large outdoor scenes, the whole mission
     PASSED (load ~5).
   - I made `outdoor` the image default and fixed the planned-path metric: the first
     `/viz_path_topic` after a new goal was still the old path.
8. Repeat mission runs (host load 12-18) stalled on leg 1 near the building at (-34,-48). I added a
   stall recovery to the runner: after 20 s idle it publishes `/clear_surr_cloud` and re-sends the
   goal, as an operator would re-click. It did not free the drone (8 re-sends). The default demo
   still passes with the final image.

## Result

Final default demo (final image; load 11.6):
```
[demo] map=factory start=(0,0,1.5) goals=100,47,3 airfar_config=outdoor host_load: 11.61 12.49 10.75
[demo] goal 1/1 -> (100.0, 47.0, 3.0) from (0.0, 0.0, 1.0), straight-line 110.5 m
[demo] goal 1 REACHED in 36.1 s: flown 133.6 m (straight 110.5 m, first full planned path 111.6 m), path search mean 1.47 ms / max 4.71 ms over 282 cycles, V-graph update mean 221.1 ms, min clearance 0.87 m, stall re-sends 0
[demo] SUMMARY: 1/1 goals reached; total flown 133.6 m; path search mean 1.46 ms (p95 2.69, max 4.71, n=285); V-graph update mean 218.7 ms (p95 381.1)
[demo] RESULT: PASS
[lidar_sim] collisions(ticks<0.30m)=0
```
The earlier final run (same goal, load ~5) reached it with 133.7 m flown, 1.69 ms mean path search
and 262 ms mean V-graph update. The grid reference for this goal is 130.3 m.

Successful 3-goal mission (`AIRFAR_CONFIG=outdoor`, host load 5.4):
```
[demo] goal 1 REACHED in 131.0 s: flown 336.6 m (straight 176.9 m, first planned path 178.9 m), path search mean 0.74 ms / max 2.87 ms over 974 cycles, V-graph update mean 135.2 ms, min clearance 0.83 m
[demo] goal 2 REACHED in 83.9 s: flown 315.0 m (straight 282.7 m), path search mean 2.69 ms / max 5.63 ms over 684 cycles, V-graph update mean 153.8 ms, min clearance 0.96 m
[demo] goal 3 REACHED in 89.3 s: flown 324.7 m (straight 282.2 m), path search mean 4.49 ms / max 8.43 ms over 628 cycles, V-graph update mean 191.8 ms, min clearance 1.50 m
[demo] SUMMARY: 3/3 goals reached; total flown 976.3 m; path search mean 2.35 ms (p95 5.11, max 8.43, n=2288); V-graph update mean 156.1 ms (p95 359.7)
[demo] RESULT: PASS
[lidar_sim] collisions(ticks<0.30m)=0
```
Timers parsed from the planner's stdout for that run:

| timer | n | mean | median | p95 | max |
|---|---|---|---|---|---|
| Path_Searching | 2294 | 2.36 ms | 2.33 ms | 5.12 ms | 8.43 ms |
| Path_planning (search + traversability update) | 1148 | 14.4 ms | 7.1 ms | 51.6 ms | 273 ms |
| Graph_mapping | 1148 | 156.6 ms | 123.4 ms | 360.5 ms | 661 ms |

The planned-path length printed for legs 2 and 3 of this run (4.7 and 2.9 m) came from the old
metric bug fixed in step 7, so it is omitted above.

Grid reference (`grid_reference_path.py`: 0.5 m voxels, 0.8 m inflation, 26-connected Dijkstra, z 0.5-30 m):

| leg | reference | flown |
|---|---|---|
| 0 -> G1 | 187.2 m | 336.6 m (unknown space; explored a dead end) |
| G1 -> G2 | 309.7 m | 315.0 m (~98 % path quality) |
| G2 -> G1 | 309.7 m | 324.7 m (mostly known graph) |

The grid path over-estimates Euclidean length by a few %.

Comparison with the paper (Factory; i7-12700H laptop vs. this shared 16-core host under load):

| | Paper | Here |
|---|---|---|
| Search time | 15.5 ms initial, 61.8 ms refined | 2.7-4.5 ms mean, under 9 ms max on the 310 m legs |
| V-graph update | 153.6 ms | 154-192 ms (300 m legs) |
| Path quality vs A* | 95.8-97.6 % | ~95-98 % vs. the grid reference on the 310 m legs |
| System-level travel distance (different goals) | 973.5 m | 976.3 m for my 3 goals (coincidence of totals; goals differ) |

Mission runs that stalled:
- `default.yaml`, load ~7: stopped at (-88.7,-121.2) after 170 m.
- `outdoor.yaml`, load ~8: stopped at (-57,-49) after 120 m.
- `outdoor.yaml` with stall recovery, load ~18: stopped at (-34,-48) after 354 m, 8 re-sends without effect.

All stalls happened on leg 1 near buildings, with 0 collisions.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Bottle101__Air-FAR.git
cd Bottle101__Air-FAR
docker build --progress=plain -t osrr/bottle101__air-far:demo .
docker run --rm --name osrr_airfar -e ROS_DOMAIN_ID=249 osrr/bottle101__air-far:demo          # ~1.5 min, RESULT: PASS
# long Factory mission (flaky, see notes); keep the full log:
docker run --rm --name osrr_airfar -e GOALS="-130,-120,3;100,47,3;-130,-120,3" -e GOAL_TIMEOUT=600 \
    -e DEMO_LOG=/out/mission.log -v $PWD/out:/out osrr/bottle101__air-far:demo
# reference path on the host (needs numpy scipy scikit-image):
python3 docker/grid_reference_path.py factory/map.ply -- 0,0,1.5 -130,-120,3 100,47,3
```
Other environments: `-e MAP=urban_city` (town, village, old_town, office_building_1/2). The map
is downloaded at start (0.4-0.75 GB zip); goals and start must be chosen for that map.

## Limitations / notes

- **Lidar is approximate.** It is not the Unity lidar: nearest map point per angular bin, from a
  surface-sampled point cloud, with no noise and a guessed FOV and range (360 x +-60 deg, 30 m).
  Unity sensor parameters are not documented in the repos.
- **Long missions stall.** The drone sometimes stops for good: no free local path, and Air-FAR
  only replans on motion or a new goal. Re-sending the goal and clearing the local planner cloud
  did not help. This may be an artifact of the simulated scan; I could not compare against Unity
  without a GPU.
- **Runs are not deterministic.** Timing-dependent behavior under a loaded host (load 5-18;
  other replications ran in parallel) changes trajectories between runs. The timings above are
  on this shared host, CPU only.
- **No baselines.** The comparison planners (A*, RRT*, BIT*, FAR, Ego-Planner) are not in the
  repo, so Tables I-IV are only partly reproduced. The paper's start and goal positions are not
  given, so my goals are hand-picked on streets of the Factory map.
- **No separate known-environment mode.** The code has no prior-map loading mode for planning
  (graph_decoder only saves and loads graphs). The "known" case here is re-planning over the
  V-graph built during earlier legs.
- **Upstream bug.** The OpenCV flann abort is a real upstream bug and is fixed only by the
  Docker-side patch.
- **Expected shutdown message.** The "REQUIRED process [airfar_demo_runner] has died!" line at the
  end is the intended shutdown once the runner finishes.

## Rerun (2026-12-10): upstream Unity simulator on the GPU, long mission, stall analysis

Host load 4-6 (16 cores); every container ran with `--cpus=3`. GPU runs used `--gpus all` after
checking that no other user's process was on the GPU (none was; the GPU stayed at 34-37 C and
used about 1.5 GB). CPU runs used `-e NVIDIA_VISIBLE_DEVICES=void`. Some CPU and Unity runs ran
in parallel (one of each).

### Unity headless on the GPU

1. **Unity binary.** `factory.zip` (same Google Drive file as before) contains
   `factory/environment/factory.x86_64`, a Unity 2022.3.11f1 Linux player
   (`cmu_vla_challenge_unity`). Its `Assembly-CSharp.dll` publishes `/registered_scan` (map frame)
   and subscribes `/unity_sim/set_model_state`, which vehicleSimulator publishes in `unity` mode.
   It connects to ROS-TCP-Endpoint at 127.0.0.1:10000.
2. **`docker/Dockerfile.unity`.** It is layered on the CPU image and adds:
   - Xvfb and VirtualGL 3.1.1 (GitHub .deb);
   - `ros_tcp_endpoint`, built from the same pinned dev-env checkout;
   - the factory player, fetched with gdown.

   `docker/run_demo_unity.sh` starts Xvfb, then `docker/demo_unity.launch`, which is `demo.launch`
   plus the endpoint, with `map_lidar_sim.py` running with `publish_scan:=false` as a
   clearance/collision monitor only. It then starts the player with `vglrun -d egl`, so the
   player's GLX calls are rendered on the GPU through EGL, with no Xorg and no host display. Player log:
   ```
   GfxDevice: creating device client; threaded=1; jobified=1
   Renderer: NVIDIA GeForce RTX 3090/PCIe/SSE2
   Version:  4.5.0 NVIDIA 595.112.07
   OPENGL LOG: Creating OpenGL 4.5 graphics device ; Context level  <OpenGL 4.5>
   ```
3. **First full run.** The endpoint died with exit code 127. Its script starts with
   `#!/usr/bin/env python`, so I added `python-is-python3`. After that the log showed
   `Connection from 127.0.0.1`. Unity scans have about 30.6k points at 3.8 Hz (`rostopic hz`, with
   Unity and the whole ROS stack sharing 3 CPUs).
4. **Unity default demo, old recovery (clear the local cloud and re-send the goal).** Both runs
   stalled for good:
   - after 47.7 m at (12.8, 24.5, 2.8);
   - after 95.6 m at (85.1, 3.3, 4.9).

   So the stall is not caused by the approximate CPU lidar.

### Why the drone stops (both simulators)

I added a `stall diag` line to `demo_runner.py`. It prints the Air-FAR `/way_point` relative to the
vehicle, the local planner `/path` size, and the current `/registered_scan` near the line of sight.
Stalls observed:

| sim | stall position | waypoint | bearing off heading | dz | local path poses | waypoint to nearest obstacle |
|---|---|---|---|---|---|---|
| Unity | (12.8, 24.5, 2.8) | 5.0 m | ~10 deg | +1.3 m | 1 | 1.42 m (obstacle 0.36 m from the line of sight) |
| Unity | (85.1, 3.3, 4.9) | 19.5 m | -10 deg | -3.4 m | 1 | 0.51 m |
| Unity | (74.4, 28.7, 4.8) | 11.1 m | +8/+10 deg | -1.1 m | 1 | 3.2 m (1198 scan points within 0.5 m of the line) |
| CPU | (-56.5, -47.7, 4.2) | 5.8 m | +10 deg | -1.7 m | 1 | 0.78 m |
| CPU | near (22, 21, 5) | 5-6 m | 0/-10 deg | -1.2/-1.5 m | 1 | 0.80-1.22 m |
| CPU | (-3.2, 9.2, 1.5) | 6.0 m | +10 deg | +1.1 m | 1 | 1.01 m |

The mechanism is the same every time (checked in the pinned dev-env sources):

- **Local planner.** `localPlanner.cpp` only scores precomputed forward paths within
  `sensorMaxYaw`=40 deg and `sensorMaxPitch`=25 deg of the vehicle attitude. A path is blocked by
  any scan point within the search radius (1.2 m horizontal, 0.8 m vertical, times the path
  scale) up to the waypoint distance + `stopDis` (1 m). The waypoint is a V-graph vertex close to
  an obstacle edge, often above or below it, or the line to it is occluded. So every candidate
  path is blocked, at every scale down to `minPathScale`, and `/path` is a single zero pose.
- **Path follower.** `pathFollower.cpp` turns in place only when the waypoint is more than
  `stopRotYaw2`=10 deg off heading. It stops turning at 10 deg, which is exactly the bearing in
  almost every stall.
- **Air-FAR.** It keeps emitting the same waypoint and logs `DG: Wait for robot to move...`,
  because it updates only on motion. Re-sending the goal and clearing the local planner's kept
  cloud (the old recovery) change nothing.

### Recovery

The fix is a manual teleop back-off. Under `STALL_RECOVERY=nudge`, now the default, after 20 s
idle the runner:
1. publishes `/joy` with axes[5]=-1 (pathFollower manual mode) and axes[4]=-0.5 for 1.5 s (about
   3 m backwards at `manualSpeedXY`=4 m/s), then zero sticks for 1 s;
2. clears the local cloud and re-sends the goal with the Goalpoint3D `/joy` message (autonomy on).

This is what an operator does with the dev environment's virtual joystick. The vehicle moves,
Air-FAR replans, and the local planner sees a different forward cone. Every stall in
recovery-mode runs was freed by 1 or 2 back-offs, with 0 collisions (the map-distance monitor
ticks below 0.30 m stayed at 0).

### Runs

Default goal (100, 47, 3) from (0, 0, 1.5), Factory:

| run | recovery | result | flown | path search mean / max | V-graph update mean |
|---|---|---|---|---|---|
| Unity default2 | resend | stalled at 47.7 m | - | 0.28 ms / 0.66 ms | 152 ms |
| Unity default3 | resend | stalled at 95.6 m (300 s timeout) | - | 0.60 / 1.49 ms | 148 ms |
| Unity default_nudge1 | nudge | REACHED 34.6 s, 0 stalls | 131.9 m | 0.63 / 2.30 ms | 152 ms |
| **Unity final (image default)** | nudge | **REACHED 42.1 s, 0 stalls** | 148.6 m | 0.77 / 1.54 ms | 164 ms |
| CPU final (image default) | nudge | REACHED 44.9 s, 0 stalls | 148.6 m | 0.56 / 1.69 ms | 117 ms |

3-goal mission (-130,-120,3) -> (100,47,3) -> (-130,-120,3), 600 s per goal:

| run | recovery | goals | total flown | leg 2 / leg 3 path search mean (max) | leg 2 / leg 3 V-graph update mean | stalls |
|---|---|---|---|---|---|---|
| **Unity mission_nudge1** | nudge | **3/3 PASS** | 866.0 m (222.1 + 324.6 + 319.3) | 4.17 (6.97) / 6.24 (8.35) ms | 290 / 474 ms | 0 |
| **Unity mission_nudge2** | nudge | **3/3 PASS** | 854.2 m (214.6 + 320.2 + 319.5) | 5.07 (7.77) / 7.14 (9.68) ms | 280 / 442 ms | 0 |
| Unity mission_resend2 | resend | 2/3 FAIL | 660.1 m | 4.41 (7.84) / - | 274 / - | leg 3 deadlocked, 29 re-sends |
| Unity mission_resend1 | resend | (lost) | - | - | - | runner bug (format string) on the leg-2 stall, fixed |
| CPU cpu_mission_resend1 | resend | (lost) | - | - | - | same runner bug on a leg-2 stall |
| CPU cpu_mission_resend2 | resend | stopped by me | - | - | - | leg 1 deadlocked, 10 re-sends without effect |
| **CPU cpu_mission_nudge1** | nudge | **3/3 PASS** | 1046.1 m (365.7 + 362.3 + 318.0) | 2.04 (4.15) / 3.79 (6.16) ms | 134 / 183 ms | 2 (leg 2), both freed |
| **CPU cpu_mission_nudge2** | nudge | **3/3 PASS** | 952.6 m (287.0 + 349.4 + 316.1) | 2.56 (4.97) / 4.29 (7.85) ms | 106 / 213 ms | 1 (leg 1), freed |

Planner stdout timers over whole missions:

| run | Path_Searching mean / p95 / max | Graph_mapping (V-graph update) mean / median / p95 |
|---|---|---|
| Unity mission_nudge1 | 3.34 / 6.44 / 8.35 ms | 289 / 240 / 576 ms |
| Unity mission_nudge2 | 4.12 / 7.43 / 9.68 ms | 297 / 271 / 553 ms |
| CPU cpu_mission_nudge1 | 1.75 / 3.95 / 6.16 ms | 138 / 114 / 257 ms |
| CPU cpu_mission_nudge2 | 2.35 / 4.55 / 7.85 ms | 137 / 120 / 252 ms |

Final default demo with the Unity image (plain `docker run`, no extra env):
```
[demo] GPU: NVIDIA GeForce RTX 3090, 595.112.07
[demo] vgl OpenGL renderer string: NVIDIA GeForce RTX 3090/PCIe/SSE2
[demo] map=factory (Unity) start=(0,0,1.5) goals=100,47,3 airfar_config=outdoor host_load: 3.84 5.59 5.89
[INFO] [1796910556.375180]: Connection from 127.0.0.1
[demo] goal 1 REACHED in 42.1 s: flown 148.6 m (straight 110.5 m, first full planned path 118.7 m), path search mean 0.77 ms / max 1.54 ms over 370 cycles, V-graph update mean 164.2 ms, min clearance 0.87 m, stall re-sends 0
[demo] SUMMARY: 1/1 goals reached; total flown 148.6 m; path search mean 0.76 ms (p95 1.35, max 1.54, n=374); V-graph update mean 161.6 ms (p95 328.3)
[demo] RESULT: PASS
[lidar_sim] collisions(ticks<0.30m)=0
```

### Comparison with the paper (Factory)

| | Paper (i7-12700H) | Unity (GPU render, 3 CPUs shared with the player) | CPU map lidar |
|---|---|---|---|
| Path search time | 15.5 ms initial, 61.8 ms refined, "<20-30 ms for >300 m paths" | 4.2-7.1 ms mean, under 10 ms max on the 283 m legs | 2.0-4.3 ms mean, under 8 ms max |
| V-graph update | 153.6 ms | 160 ms on the 110 m goal; 280-474 ms mean on the 283 m legs | 106-213 ms on long legs |
| Mission completion | (not reported as a rate) | 2/2 with back-off; 0/3 without it | 2/2 with back-off; 0/2 without it |
| Travel distance | 973.5 m (different goals) | 854-866 m for my 3 goals | 953-1046 m |

- **Path search** stays well below the paper's times with both sensors.
- **V-graph update** is about twice the paper's value on long Unity legs. The Unity scan is
  denser, and the player's own CPU work (physics, scan readback, ROS-TCP serialization) shares the
  container's 3 CPUs with Air-FAR. With the CPU lidar it matches the paper, as in the first run.
- **Flown distance** on the 283 m legs is 320-332 m in Unity (the grid reference path is 310 m).

### How to reproduce (GPU variant)

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Bottle101__Air-FAR.git
cd Bottle101__Air-FAR
docker build --progress=plain -t osrr/bottle101__air-far:demo .
docker build --progress=plain -f docker/Dockerfile.unity -t osrr/bottle101__air-far:unity .
docker run --rm --name osrr_airfar_unity --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/bottle101__air-far:unity   # ~1.5 min, RESULT: PASS
docker run --rm --name osrr_airfar_unity --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e GOALS="-130,-120,3;100,47,3;-130,-120,3" -e DEMO_LOG=/out/mission.log -v $PWD/out:/out osrr/bottle101__air-far:unity   # ~5 min
# old behaviour without the teleop back-off: -e STALL_RECOVERY=resend
```
Needs an NVIDIA GPU with the container toolkit; no host X server.

### Notes added by the rerun

- **Superseded note.** The first run's note "I could not compare against Unity without a GPU" no
  longer holds. Unity runs, and the stall reproduces with it.
- **The Unity lidar is still not the paper's exact setup.** The player is the dev environment's
  published binary, but the paper's hardware ran it at full speed. Here Unity, the ROS stack and
  Air-FAR share 3 CPUs, and the scan rate is about 3.8 Hz.
- **Possible upstream fix (not applied).** A real fix belongs in the dev environment, outside
  Air-FAR: let pathFollower rotate or back off when `/path` stays empty. Alternatively, Air-FAR
  could replan when the vehicle stays idle.

### Image hygiene

Intermediate images I built were removed by ID. The final images are
`osrr/bottle101__air-far:demo` (4.9 GB) and `osrr/bottle101__air-far:unity` (5.7 GB).
