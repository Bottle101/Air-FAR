# Air-FAR (ICRA 2025) - headless, CPU-only replication image.
#
# Upstream runs Air-FAR on top of the "Aerial Autonomy Development Environment" whose sensor
# simulation is a prebuilt Unity binary (GPU renderer). This image builds that environment's ROS
# packages (vehicle_simulator kinematics, local_planner/pathFollower, terrain_analysis[_ext]) but
# replaces the Unity lidar with docker/airfar_demo/scripts/map_lidar_sim.py, which simulates the
# registered lidar scan from the environment's prior point-cloud map (map.ply). No GPU, no X.
#
# Build:   docker build --progress=plain -t osrr/bottle101__air-far:demo .
# Run the default demo (factory, unknown environment, 1 goal; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --name osrr_airfar -e ROS_DOMAIN_ID=249 osrr/bottle101__air-far:demo
# Mission in the paper's Factory env: out to a far goal, then back (graph already built = known env):
#          docker run --rm --name osrr_airfar -e GOALS="-130,-120,3;100,47,3;0,0,2" -e GOAL_TIMEOUT=900 \
#              osrr/bottle101__air-far:demo
# Other environments (downloaded on the fly from the authors' Google Drive, ~0.4-1 GB zip each,
# only map.ply is kept): -e MAP=urban_city|town|village|old_town|office_building_1|office_building_2
#          (mount -v $PWD/maps:/maps to keep them). Env vars: START="x,y,z", AIRFAR_CONFIG=outdoor (default here)|default,
#          LOCAL_CONFIG=indoor|outdoor, ROS_PORT (ROS 1 master port, default 11549).
#          STALL_RECOVERY=nudge (default: if idle 20 s, 1.5 s manual teleop back-off via /joy, then re-send
#          the goal) | resend (only clear the local cloud and re-send the goal).
# GPU variant with the upstream Unity simulator rendering the lidar: docker/Dockerfile.unity.
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git unzip python3-pip python3-numpy python3-scipy python3-catkin-tools \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir "gdown==5.2.0"

# Bake the default environment's prior map (factory, the paper's large-scale scene) into the image.
COPY docker/fetch_map.sh /opt/airfar_docker/fetch_map.sh
RUN /opt/airfar_docker/fetch_map.sh factory /maps

# Aerial Autonomy Development Environment (Unity branch used by the Air-FAR README), pinned.
ARG AADE_COMMIT=f9e14e43cef462c2bd3e0e1668d9d2f2fa5916b3
RUN mkdir -p /ws && cd /ws \
    && git clone -b noetic https://github.com/Bottle101/aerial_autonomy_development_environment.git aade \
    && cd aade && git checkout ${AADE_COMMIT} \
    && unzip -q src/local_planner/paths/path_files.zip -d src/local_planner/paths \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release \
         -DCATKIN_WHITELIST_PACKAGES="local_planner;terrain_analysis;terrain_analysis_ext;vehicle_simulator;visualization_tools"

# Air-FAR itself (this repository) + the demo harness package.
COPY src /ws/airfar/src
# Robustness patch (upstream crash: cv::flann knnSearch with k > #contour nodes, see docker/patches).
COPY docker/patches /opt/airfar_patches
RUN cd /ws/airfar && git apply -v /opt/airfar_patches/*.patch && rm -f src/CMakeLists.txt \
    && . /ws/aade/devel/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -DCATKIN_BLACKLIST_PACKAGES="waypoint_rviz_plugin"

# Demo harness (python only: found through ROS_PACKAGE_PATH=/ws/airfar/src, no build needed).
COPY docker /opt/airfar_docker
RUN cp -r /opt/airfar_docker/airfar_demo /ws/airfar/src/airfar_demo

ENV ROS_DOMAIN_ID=249
CMD ["/opt/airfar_docker/run_demo.sh"]
