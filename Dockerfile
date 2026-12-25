# SEB-Naver (IROS 2025): headless simulation demo. Needs an NVIDIA GPU: the terrain mapping
# (terrain_analyzer) is written in CUDA and has no working CPU build in this release.
#
# Build:  docker build -t sebnaver:demo .
# Run:    docker run --rm --gpus all sebnaver:demo              # short version of the parts below
#         docker run --rm --gpus all sebnaver:demo mapping      # Fig. 6: GPU mapping time
#         docker run --rm --gpus all sebnaver:demo nav          # closed loop: lidar, map, plan, MPC
#         docker run --rm --gpus all sebnaver:demo planning     # random pairs, terrain known (as Table II)
#         docker run --rm --gpus all sebnaver:demo lidar        # random pairs, map from the simulated lidar
#         docker run --rm --gpus all sebnaver:demo all          # all of them, long version
# Add -e SETTINGS=alt for the attitude limit of the paper and another stop test of the optimiser
# (see run_demo.sh). The exit code tells if the working parts work; -e STRICT=1 asks for all criteria.
# With --build-arg PATCH=suggested_fixes the image is built with docker/patches/suggested_fixes.patch.
# Add -v <dir>:/out to keep the logs and the CSV files (<dir> writable by uid 1000).
#
# The README's plain catkin_make also builds the drivers of the real robot (Livox SDK needed);
# only the packages used by plan_manage/multi_sim.launch are built here.
FROM nvidia/cuda:11.1.1-devel-ubuntu20.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        build-essential cmake git pkg-config python3-numpy \
        libeigen3-dev libopencv-dev libpcl-dev coinor-libipopt-dev liblapack-dev \
        ros-noetic-ros-base \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-ompl \
        ros-noetic-tf ros-noetic-tf-conversions ros-noetic-eigen-conversions \
        ros-noetic-ackermann-msgs ros-noetic-visualization-msgs ros-noetic-cmake-modules \
        ros-noetic-rviz \
    && rm -rf /var/lib/apt/lists/*

# CasADi for the MPC. Its Opti "sqpmethod" solver uses the qpOASES plugin (off by default in CMake).
RUN apt-get update && apt-get install -y --no-install-recommends gfortran \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --depth 1 -b 3.5.5 https://github.com/casadi/casadi.git /tmp/casadi \
    && cmake -S /tmp/casadi -B /tmp/casadi/build -DCMAKE_BUILD_TYPE=Release \
       -DWITH_IPOPT=ON -DWITH_LAPACK=ON -DWITH_QPOASES=ON -DWITH_EXAMPLES=OFF \
    && cmake --build /tmp/casadi/build -j2 && cmake --install /tmp/casadi/build \
    && ldconfig && rm -rf /tmp/casadi

# path_search does not use the include folder that find_package(ompl) returns (issue #2)
RUN ln -s /opt/ros/noetic/include/ompl-*/ompl /usr/local/include/ompl \
    && ln -s "$(find /opt/ros/noetic/lib -name libompl.so)" /usr/local/lib/libompl.so && ldconfig

COPY src /ws/src
COPY docker/patches /ws/patches
ARG PATCH=""
RUN if [ -n "$PATCH" ]; then patch -d /ws -p1 < "/ws/patches/$PATCH.patch"; fi
# Message headers first: kimatic_simulator and mpc_controller do not declare that they need them
# (issues #4 and #6 of the repository: "tank_sdk/TankCMD.h: No such file or directory").
RUN . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
       -DCMAKE_CUDA_FLAGS="-O3" \
       -DCATKIN_WHITELIST_PACKAGES="tank_sdk;mpc_controller;laser_simulator;kimatic_simulator;catkin_simple;decomp_ros_msgs;decomp_ros_utils;tools;path_search;plan_manage;se2_grid_core;se2_grid_msgs;se2_grid_ros;terrain_analyzer" \
       tank_sdk_generate_messages mpc_controller_generate_messages \
       se2_grid_msgs_generate_messages decomp_ros_msgs_generate_messages \
    && catkin_make -j2

COPY docker/sebnaver_demo /ws/src/sebnaver_demo
RUN . /opt/ros/noetic/setup.sh && cd /ws \
    && chmod +x src/sebnaver_demo/scripts/* \
    && catkin_make -j2 -DCATKIN_WHITELIST_PACKAGES="tank_sdk;mpc_controller;laser_simulator;kimatic_simulator;catkin_simple;decomp_ros_msgs;decomp_ros_utils;tools;path_search;plan_manage;se2_grid_core;se2_grid_msgs;se2_grid_ros;terrain_analyzer;sebnaver_demo"

RUN useradd -m -u 1000 demo && mkdir /out && chown demo /out
ENV OUT_DIR=/out PYTHONUNBUFFERED=1
USER demo
ENTRYPOINT ["/ws/src/sebnaver_demo/scripts/run_demo.sh"]
CMD ["quick"]
