# CLAUDE.md

## What this is

Code for **CAT-RRT: Motion Planning that Admits Contact One Link at a Time**
(Nechyporenko, Escobedo, Kadekodi, Roncone, IROS 2023). A Franka Panda motion
planner that treats contact with (point-cloud / sphere) obstacles as a high cost
rather than a collision, using a per-link vector-field cost and per-link adaptive
T-RRT thresholds.

The repo is a catkin workspace skeleton (ROS 1 Noetic):

- `src/tacbot/` -- the application package: `ContactPlanner` (obstacle scenes,
  per-link repulsive/attractive field, planner selection), `BasePlanner`
  (PlanningSceneMonitor, MoveIt OMPL planning context, time parameterisation),
  `ContactPerception` (adds table/safety-perimeter collision objects, point-cloud
  subscription), `Visualizer` (RViz markers), `PandaInterface` (libfranka control
  of the real robot). Nodes: `generate_contact_plan` (main demo),
  `plan_and_execute`, `joint_knot_plan`, `publish_pc_bag`, `broadcast_tf`.
  `archive/` holds old, unbuilt code (including an outdated benchmark).
- `src/my_moveit_context/` -- builds a MoveIt `ModelBasedPlanningContext`
  directly (no move_group) so tacbot can swap in custom OMPL planners.
- Git submodules (not checked out here, SSH URLs): forks of `moveit`
  (`nataliya-dev/moveit` noetic-devel), `omplapp` -> `ompl`
  (`nataliya-dev/ompl`, where the algorithm lives:
  `geometric/planners/rrt/ContactTRRT` = CAT-RRT, `VFUpstreamCriterion`,
  `VFMagnitude` objectives), `libfranka`, `franka_ros`, `ruckig`, `boost_sml`.

Planner names used in code: `ContactTRRTDuo` + `FieldAlign` = CAT-RRT;
baselines `RRTstar`/`BITstar` + `FieldMagnitude` (obstacle-overlap cost),
`ClassicTRRT`, `VFRRT` + `UpstreamCost`. Obstacle scenes 1-4 are spheres
(r = 0.1 m) sampled into point obstacles in `ContactPlanner::setObstacleScene`;
goal option 1 = `{-1.0, 0.7, 0.7, -1.0, -0.7, 2.0, 0.0}`, start = SRDF "ready".

## Build (upstream way)

`install-ws-ubuntu.sh -i` then `-b` (apt deps, wstool, builds ruckig, libfranka
0.10.0, omplapp/ompl in-tree, then `catkin build`). Requires SSH access for the
submodules.

## Run (upstream way)

```
roslaunch tacbot panda.launch                 # Gazebo + RViz (optional)
roslaunch tacbot generate_contact_plan.launch # plans with CAT-RRT, then asks to execute on the robot
```

## Docker (replication)

`Dockerfile` (root, added for OSRR replication): `ros:noetic-ros-base-focal`;
builds the OMPL fork (@053f65c) into `/usr/local`, the MoveIt fork (@7d75bb0,
only moveit_core / ros_planning / occupancy_map_monitor / ros_perception /
planners_ompl / kinematics), `panda_moveit_config` (@b5ce355), tacbot,
my_moveit_context and `docker/catrrt_bench` (headless benchmark node).
libfranka, ruckig, franka_description come from apt.

```
docker build --progress=plain -t osrr/hiro-group__cat-rrt:demo .
docker run --rm --cpus=3 --name osrr_catrrt -e ROS_DOMAIN_ID=392 \
  -e ROS_MASTER_URI=http://localhost:11692 -v $PWD/results:/results osrr/hiro-group__cat-rrt:demo
```

`docker/run_demo.sh` starts a roscore, runs `catrrt_bench` (launch file
`docker/catrrt_bench/launch/bench.launch`, same parameters as
`generate_contact_plan.launch`) for scenes 3 and 4 with CAT-RRT and RRT*/BIT*,
writes `/results/bench.csv` and prints a Table-II-like summary and
`[demo] RESULT: PASS|FAIL` (PASS = CAT-RRT found at least one exact plan in every scene).
Env knobs: `SCENES`, `CAT_TRIALS`, `BASE_TRIALS`, `TIME`, `PLANNERS_BASE`.
Penetration depth is measured with MoveIt's Bullet collision env against the
scene spheres (max per link per trajectory, mm).

### Planner-version variants (`docker/Dockerfile.paper2023`)

The pinned OMPL fork (053f65c, 2023-09) uses `perLinkTransitionTestJnt`
(post-submission, 2023-06-27) and, with the default image, CAT-RRT rarely
finds a plan within 60 s. `docker/Dockerfile.paper2023` is layered on the
default image and rebuilds OMPL + tacbot + catrrt_bench with only
`ContactTRRT.{h,cpp}` changed:

```
# paper-era transition test (perLinkTransitionTestCart, OMPL fork a16f20ab, 2023-05)
docker build -f docker/Dockerfile.paper2023 -t osrr/hiro-group__cat-rrt:paper2023 .
# first Jnt version (78b18732, 2023-06: thresh += 0.05 on failure)
docker build -f docker/Dockerfile.paper2023 --build-arg CONTACTTRRT_REF=78b18732 -t osrr/hiro-group__cat-rrt:ompl-78b1873 .
# pinned version, per-link cost negated to the paper's Eq. 4 sign, C = -(v . d)
docker build -f docker/Dockerfile.paper2023 --build-arg CONTACTTRRT_REF=053f65c6 --build-arg NEGATE_JNT_COST=1 -t osrr/hiro-group__cat-rrt:negcost .
```
Run them exactly like the default image (same env knobs).
