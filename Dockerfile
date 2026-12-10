# CAT-RRT (IROS 2023) -- headless replication image (OSRR).
#
# Builds the authors' OMPL fork (ContactTRRT = CAT-RRT, VF objectives), the
# authors' MoveIt fork (only the packages tacbot needs), panda_moveit_config,
# and the repo's catkin packages (tacbot, my_moveit_context), plus a small
# headless benchmark node (docker/catrrt_bench) that runs CAT-RRT and the
# paper's baselines (RRT*, BIT*) on the paper's sphere scenes and measures
# success / planning time / EE path length / per-link penetration depth.
#
# Build:
#   docker build --progress=plain -t osrr/hiro-group__cat-rrt:demo .
# Run the default demo (scene 3 and 4, CAT-RRT + RRT* + BIT*, few trials):
#   docker run --rm --cpus=3 --name osrr_catrrt -e ROS_DOMAIN_ID=392 \
#       -e ROS_MASTER_URI=http://localhost:11692 osrr/hiro-group__cat-rrt:demo
# Options (env): SCENES="3 4"  CAT_TRIALS=8  BASE_TRIALS=2  TIME=60
#   PLANNERS_BASE="RRTstar:FieldMagnitude,BITstar:FieldMagnitude"
# Results CSV: /results/bench.csv (mount -v $PWD/results:/results to keep it).
# Upstream entry point (plans once with CAT-RRT and waits for user input to
# execute on the real robot -- not headless):
#   roslaunch tacbot generate_contact_plan.launch
FROM ros:noetic-ros-base-focal

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git pkg-config wget python3-catkin-tools python3-pandas \
      libboost-serialization-dev libboost-filesystem-dev libboost-system-dev \
      libboost-program-options-dev libboost-test-dev libeigen3-dev libyaml-cpp-dev \
      libpoco-dev nlohmann-json3-dev libnlopt-dev libnlopt-cxx-dev libfcl-dev libbullet-dev \
      libglew-dev libomp-dev freeglut3-dev libgl1-mesa-dev libqhull-dev libassimp-dev \
      ros-noetic-rosparam-shortcuts ros-noetic-object-recognition-msgs ros-noetic-octomap-msgs \
      ros-noetic-octomap ros-noetic-eigen-stl-containers ros-noetic-geometric-shapes \
      ros-noetic-srdfdom ros-noetic-pybind11-catkin ros-noetic-warehouse-ros \
      ros-noetic-eigenpy ros-noetic-trac-ik-lib ros-noetic-nlopt ros-noetic-moveit-msgs \
      ros-noetic-moveit-resources-panda-moveit-config \
      ros-noetic-controller-interface ros-noetic-tf-conversions ros-noetic-pcl-ros \
      ros-noetic-rosbag ros-noetic-ruckig ros-noetic-libfranka ros-noetic-franka-description \
      ros-noetic-kdl-parser ros-noetic-urdf ros-noetic-xacro ros-noetic-tf2-eigen \
      ros-noetic-tf2-geometry-msgs ros-noetic-tf2-kdl ros-noetic-eigen-conversions \
      ros-noetic-random-numbers ros-noetic-angles ros-noetic-image-transport \
      ros-noetic-cv-bridge ros-noetic-message-filters ros-noetic-nodelet ros-noetic-pluginlib \
      ros-noetic-dynamic-reconfigure ros-noetic-actionlib ros-noetic-robot-state-publisher \
      ros-noetic-kdl-conversions liborocos-kdl-dev ros-noetic-urdfdom-py \
      ros-noetic-trajectory-msgs ros-noetic-visualization-msgs ros-noetic-shape-msgs \
    && rm -rf /var/lib/apt/lists/*

# Authors' OMPL fork (submodule of nataliya-dev/omplapp@68b0561 -> ompl@053f65c)
RUN git clone https://github.com/nataliya-dev/ompl.git /opt/ompl_src \
 && cd /opt/ompl_src && git checkout 053f65c6fee977765bfb47907ace04cfe3708119 \
 && mkdir build && cd build \
 && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
      -DOMPL_BUILD_DEMOS=OFF -DOMPL_BUILD_TESTS=OFF -DOMPL_BUILD_PYBINDINGS=OFF \
      -DOMPL_BUILD_PYTESTS=OFF -DOMPL_REGISTRATION=OFF \
 && make -j${JOBS} && make install && ldconfig && rm -rf /opt/ompl_src/build

# Catkin workspace: authors' MoveIt fork (noetic-devel @7d75bb0, only the
# packages tacbot needs) + panda_moveit_config (2022-10, franka_description
# panda.urdf.xacro layout) + repo packages + benchmark helper.
RUN mkdir -p /ws/src && cd /ws/src \
 && git clone https://github.com/nataliya-dev/moveit.git && cd moveit \
 && git checkout 7d75bb045cd19b1432ae972a9619921cc6cb17f2 \
 && rm -rf moveit moveit_commander moveit_runtime moveit_setup_assistant \
      moveit_planners/chomp moveit_planners/moveit_planners moveit_planners/pilz_industrial_motion_planner \
      moveit_planners/pilz_industrial_motion_planner_testutils moveit_planners/trajopt \
      moveit_plugins moveit_ros/benchmarks moveit_ros/manipulation moveit_ros/move_group \
      moveit_ros/moveit_ros moveit_ros/moveit_servo moveit_ros/planning_interface \
      moveit_ros/robot_interaction moveit_ros/visualization moveit_ros/warehouse \
 && cd /ws/src && git clone https://github.com/ros-planning/panda_moveit_config.git \
 && cd panda_moveit_config && git checkout b5ce355

# Build the MoveIt fork first (cached layer).
RUN cd /ws && . /opt/ros/noetic/setup.sh \
 && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j${JOBS} -p1 --no-status moveit_planners_ompl moveit_ros_perception \
      moveit_kinematics panda_moveit_config

COPY src/tacbot /ws/src/tacbot
COPY src/my_moveit_context /ws/src/my_moveit_context
COPY docker/catrrt_bench /ws/src/catrrt_bench
COPY docker/patch_ws.sh /tmp/patch_ws.sh

# ContactTRRT writes debug CSVs to a hard-coded path of the authors' machine.
RUN mkdir -p /home/nn/action_ws/src/tacbot/scripts

# Build-system fixes on the copies (upstream files untouched), then build.
# tacbot links "ruckig" by bare name: LIBRARY_PATH lets ld find the apt lib.
RUN apt-get update && apt-get install -y --no-install-recommends ros-noetic-turtlesim ros-noetic-tf \
    && rm -rf /var/lib/apt/lists/* && bash /tmp/patch_ws.sh && cd /ws && export LIBRARY_PATH=/opt/ros/noetic/lib && . /opt/ros/noetic/setup.sh \
 && catkin build -j${JOBS} -p1 --no-status catrrt_bench

COPY docker/run_demo.sh /run_demo.sh
RUN chmod +x /run_demo.sh
CMD ["/run_demo.sh"]
