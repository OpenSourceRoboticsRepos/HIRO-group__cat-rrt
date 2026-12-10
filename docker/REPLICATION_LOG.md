---
venue: IROS
year: 2023
repo: HIRO-group__cat-rrt
url: https://github.com/HIRO-group/cat-rrt
commit: b855971
paper: "CAT-RRT: Motion Planning that Admits Contact One Link at a Time"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/patch_ws.sh, docker/catrrt_bench/ (CMakeLists.txt, package.xml, src/catrrt_bench.cpp, launch/bench.launch, summarize.py), docker/Dockerfile.paper2023 (planner-version variants)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic
demo: Headless benchmark of CAT-RRT (ContactTRRTDuo + FieldAlign) vs RRT* and BIT* (obstacle-overlap cost) on the paper's sphere scenes 3 and 4 (60 s limit); reports success, time, EE path length and per-link Bullet penetration depth; docker/Dockerfile.paper2023 rebuilds the same benchmark with other versions of the authors' ContactTRRT
run_command: "docker build -t osrr/hiro-group__cat-rrt:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11674 -v $PWD/results:/results osrr/hiro-group__cat-rrt:demo; variant: docker build -f docker/Dockerfile.paper2023 -t osrr/hiro-group__cat-rrt:paper2023 . && docker run (same options) osrr/hiro-group__cat-rrt:paper2023"
result: partial
result_detail: "Idle-host rerun (load ~1): the pinned planner still solves only 1/20 (scenes 3+4, 60 s; 1/36 over both runs), so host load was not the cause; RRT* 19/20 and BIT* 20/20 behave as in the paper; the slowness comes from the post-submission version of the authors' ContactTRRT: the May-2023 transition test, the June-2023 one, or the pinned one with the cost sign of the paper's Eq. 4 all solve 100/100 (50 per scene) in 0.6-1.2 s (paper: 50/50 in 16-19 s)"
fixes: "build authors' OMPL fork into /usr/local and only the needed packages of the MoveIt fork (submodules are SSH URLs); apt package name liborocos-kdl-dev; my_moveit_context/tacbot do not declare moveit_ros_planning (patched copies); missing turtlesim/tf build deps; -lruckig needs LIBRARY_PATH=/opt/ros/noetic/lib; arm_id launch arg; pinned panda_moveit_config b5ce355; created the hard-coded ContactTRRT CSV dir; wrote a headless benchmark node because generate_contact_plan waits for stdin/robot and the archived benchmark no longer compiles; rerun: BIT* runs limited to 3 trials per process (tacbot leaks a cloned mesh per field call, ~8 GB/min, process was OOM-killed); variant image swapping ContactTRRT.{h,cpp} to older fork commits or negating the per-link cost"
image_size: 4.8 GB
build_minutes: 15
work_minutes: 230
date: "2026-12-10"
---

## Summary

CAT-RRT is a contact-tolerant T-RRT variant for the Franka Panda. The planner
itself (`ContactTRRT`) and its vector-field objectives are in the authors' OMPL
fork. The repository holds the ROS/MoveIt application (`tacbot`,
`my_moveit_context`), and the forks are git submodules with SSH URLs. I added a
Docker image that builds the OMPL fork, the needed parts of the authors' MoveIt
fork and the repository packages, plus a small headless benchmark node that
runs the paper's Table II experiment (scenes 3 and 4, CAT-RRT vs RRT* and BIT*,
60 s limit).

Everything builds and plans, and the per-link penetration analysis works. The
paper's main claim did not reproduce on this host. In the paper CAT-RRT solves
50/50 trials in about 16-19 s. Here it never found an exact solution within
60 s (0/16). With a 240 s limit it always succeeded (4/4), taking 56-97 s.
RRT* and BIT* behave as in the paper: they use the full 60 s and return a path.

A rerun on an idle host (2026-12-10, load about 1) gave the same picture:
1/20 for CAT-RRT and 19/20 / 20/20 for RRT* / BIT*, so host load was not the
cause. A profile showed that the time goes into tacbot's vector-field code,
and the build was already Release. The cause is the planner version. The
pinned OMPL-fork commit (2023-09) uses a per-link transition test that was
written after the IROS submission, and its cost has the opposite sign to the
paper's Eq. 4. The May-2023 test, the June-2023 test, and the pinned test with
the paper's sign each solve 100/100 trials (50 per scene) in 0.6-1.2 s, with
EE paths of 0.9-1.6 m. The paper reports 16-19 s and 1.2 m. The paper's
qualitative claim (CAT-RRT always succeeds, much faster than RRT*/BIT*) is
therefore reproduced only with these variant images
(`docker/Dockerfile.paper2023`). The default image (pinned code) does not
reproduce it, and none of the versions matches the paper's absolute times.
Result: **partial** (unchanged).

## Repository

- `src/tacbot`: `ContactPlanner` (sphere scenes 1-4 sampled into point
  obstacles, per-link repulsive/attractive field, planner and objective
  selection), `BasePlanner` (PlanningSceneMonitor, OMPL context, time
  parameterization), `ContactPerception` (table and safety-perimeter collision
  objects), `PandaInterface` (libfranka, real robot). The main node is
  `generate_contact_plan`. The old benchmark is in `archive/` and is not built.
- `src/my_moveit_context`: creates the MoveIt `ModelBasedPlanningContext`
  directly.
- Submodules (not checked out, `git@github.com:` URLs): `nataliya-dev/moveit`
  (@7d75bb0), `nataliya-dev/omplapp` (@68b0561), which contains
  `nataliya-dev/ompl` (@053f65c, where `ContactTRRT` lives), `libfranka`,
  `franka_ros`, `ruckig`, `boost_sml`. All of them are still public over HTTPS.
- The repository has a single squashed commit from 2024-03-09, after the paper.
  The OMPL fork HEAD is from 2023-09-30.

## Steps

1. Read the README, `install-ws-ubuntu.sh`, the CMake files and the planner
   code. Found that CAT-RRT = `ContactTRRTDuo` planner + `FieldAlign`
   objective. The baselines (`RRTstar`/`BITstar` + `FieldMagnitude`) are
   selected in `ContactPlanner::changePlanner`. Got the paper's setup and
   Table II from arXiv 2310.06210: scenes 3 and 4, 60 s, 50 trials, metrics
   S/T/PL and per-link Bullet depth.
2. Dockerfile on `ros:noetic-ros-base-focal`:
   - apt dependencies. `ros-noetic-orocos-kdl` does not exist, so I used
     `liborocos-kdl-dev`.
   - Built the OMPL fork with CMake and installed it in `/usr/local`, so that
     MoveIt and tacbot use the same OMPL. `ros-noetic-ompl` is not installed.
   - Cloned the MoveIt fork and deleted every package except moveit_core,
     ros_planning, occupancy_map_monitor, ros_perception, planners_ompl and
     kinematics.
   - Added `panda_moveit_config` pinned to b5ce355 (2022-10). Newer commits
     changed the franka_description layout.
   - libfranka, ruckig and franka_description come from apt.
3. First build failure: passing `-DCMAKE_PREFIX_PATH=/usr/local;/opt/ros/noetic`
   in catkin's cmake-args hid the workspace devel spaces ("Could not find
   moveit_coreConfig.cmake"). Fixed by removing it.
4. `my_moveit_context`: `constraint_sampler_manager_loader.h: No such file`.
   The package uses moveit_ros_planning headers without declaring the
   dependency (this works upstream only with a merged MoveIt install).
   `docker/patch_ws.sh` adds the dependency to the *copies* inside the image,
   in both my_moveit_context and tacbot.
5. tacbot: `turtlesim/Pose.h` missing (broadcast_tf). Added `ros-noetic-turtlesim`
   and `ros-noetic-tf`.
6. tacbot: `cannot find -lruckig`. The target links the bare name `ruckig`, so
   I set `LIBRARY_PATH=/opt/ros/noetic/lib`.
7. Benchmark node (`docker/catrrt_bench`). `generate_contact_plan` plans once
   with CAT-RRT and then blocks on stdin to execute on the real robot. The
   archived `benchmark_planners.cpp` uses an older API, and
   `ContactPlanner::analyzePlanResponse` has an endless loop bug
   (`for (i = 0; spherical_obstacles_.size(); i++)`). My node therefore follows
   `generate_contact_plan` but loops over planners and trials. It measures
   penetration itself: it clones the planning scene, adds the scene spheres,
   and checks every trajectory waypoint with the Bullet collision detector
   (maximum depth per link L1..L8, mm). Build fixes for the node: PCL include
   dirs, and the tacbot libraries are found through the private devel dir.
   Launch fix: the `arm_id` arg needed by `planning_context.launch`.
8. Smoke tests, CAT-RRT, one trial each:
   - scene 3, 60 s: approximate solution only (failure).
   - scene 1, 60 s: solved in 54.4 s.
   - scene 3, 240 s: solved in 87.9 s.
   - About 270 tree-extension iterations/s in scene 3 and about 730/s in
     scene 1.
9. Full default demo (scenes 3 and 4, CAT-RRT 8 trials and RRT*/BIT* 2 trials
   per scene, 60 s): 24.5 min, host load 8.8-12.3 on 16 cores, container
   `--cpus=3`.
10. Extra run: CAT-RRT with a 240 s limit, 2 trials per scene: 5.7 min, load
    7-14.

## Result

Default demo (`TIME=60`), excerpt:

```
[demo] Summary (T, PL, per-link max penetration depth [mm] averaged over successful trials):
 scene         planner    S   T_s  PL_m   L1    L2     L3    L4    L5    L6    L7     L8
     3  ContactTRRTDuo  0/8   NaN   NaN  NaN   NaN    NaN   NaN   NaN   NaN   NaN    NaN
     3         RRTstar  1/2  60.2  2.55  0.0   0.0   39.8  77.9  11.0  32.8  71.9  128.5
     3         BITstar  2/2  60.0  2.55  0.0   0.0   20.9  77.9  11.0  32.8  50.6   63.2
     4  ContactTRRTDuo  0/8   NaN   NaN  NaN   NaN    NaN   NaN   NaN   NaN   NaN    NaN
     4         RRTstar  2/2  63.4  1.04  0.0  41.0  163.0  55.9  64.1  56.1  73.1   87.2
     4         BITstar  2/2  60.0  1.53  0.0  41.0  163.0  55.9  34.6  41.6  61.1   87.1
[demo] CAT-RRT successes: 0/16 scene3=0/8 scene4=0/8
[demo] RESULT: FAIL
```

All 16 CAT-RRT trials returned "Solution is approximate", meaning no exact plan
within 60 s.

CAT-RRT with `TIME=240`:

```
[bench] ContactTRRTDuo,FieldAlign,3,0,1,96.6013,2.61951,...
[bench] ContactTRRTDuo,FieldAlign,3,1,1,86.2024,2.99528,...
[bench] ContactTRRTDuo,FieldAlign,4,0,1,90.6387,3.09181,...
[bench] ContactTRRTDuo,FieldAlign,4,1,1,56.1392,2.7122,...
     3  ContactTRRTDuo  2/2  91.4  2.81  0.0   0.0   45.6  103.4  40.7  32.8  51.6  55.0
     4  ContactTRRTDuo  2/2  73.4  2.90  0.0  41.1  170.3   97.1  80.9  89.2  52.6  70.0
[demo] RESULT: PASS
```

Comparison with the paper (Table II):

| Scene | Planner | Paper S / T / PL | Here S / T / PL |
|---|---|---|---|
| 3 | RRT* | 36/50, 62.9 s, 1.7 m | 1/2, 60.2 s, 2.55 m |
| 3 | BIT* | 50/50, 60.0 s, 3.9 m | 2/2, 60.0 s, 2.55 m |
| 3 | CAT-RRT | 50/50, 18.7 s, 1.2 m | 0/8 at 60 s; 2/2 at 240 s, 91 s, 2.8 m |
| 4 | RRT* | 31/50, 63.2 s, 1.1 m | 2/2, 63.4 s, 1.04 m |
| 4 | BIT* | 50/50, 60.0 s, 1.8 m | 2/2, 60.0 s, 1.53 m |
| 4 | CAT-RRT | 50/50, 15.9 s, 1.2 m | 0/8 at 60 s; 2/2 at 240 s, 73 s, 2.9 m |

The baselines match the paper qualitatively: both use the whole budget, and
RRT* sometimes fails. CAT-RRT is about 4-5x slower than reported and gives
longer end-effector paths, not shorter ones. Its per-link depths are not lower
than the baselines' on L2-L5. My depth metric is the maximum per link and
trajectory. The paper's exact aggregation is not stated, and my values (tens to
over 100 mm for r = 0.1 m spheres) are larger than the paper's.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HIRO-group__cat-rrt.git
cd HIRO-group__cat-rrt
docker build --progress=plain -t osrr/hiro-group__cat-rrt:demo .
mkdir -p results
# default: scenes 3 and 4, CAT-RRT x8, RRT*/BIT* x2 each, 60 s limit (~25 min)
docker run --rm --cpus=3 --name osrr_catrrt -e ROS_DOMAIN_ID=392 \
  -e ROS_MASTER_URI=http://localhost:11692 -v $PWD/results:/results osrr/hiro-group__cat-rrt:demo
# longer time limit, CAT-RRT only
docker run --rm --cpus=3 -e TIME=240 -e CAT_TRIALS=2 -e BASE_TRIALS=0 \
  -e ROS_MASTER_URI=http://localhost:11692 -v $PWD/results:/results osrr/hiro-group__cat-rrt:demo
```

The per-trial CSV is in `results/bench.csv` and the full node logs are in
`results/bench_scene*.log`.

## Limitations / notes

- The repository is a single post-paper commit (2024-03), and the OMPL fork
  HEAD is 2023-09. The code may differ from the version used for the paper,
  for example in field scaling, thresholds or goal bias. Other possible causes
  of the slowdown are the 3-CPU cap and the shared host (load ~8-14). The
  planner is single-threaded, though, so the cap matters little, and a 4-5x
  per-core gap to an i9 is unlikely.
- The obstacles are soft point obstacles. Only the table, the safety perimeter
  and self-collisions are hard constraints, so every planner passes through
  the spheres.
- The number of trials is small (8 / 2 per planner and scene, against 50 in
  the paper) because of the 60 s per trial cost. T-RRT and VF-RRT (scenes 1-2
  in the paper) were not run, but they can be selected with
  `PLANNERS_BASE=ClassicTRRT:FieldMagnitude` / `VFRRT:UpstreamCost`.
- Not replicated: real-robot execution (`PandaInterface`, libfranka), Gazebo
  (`panda.launch`) and point-cloud perception (`/oak/points`).
- No GPU needed.

## Rerun (2026-12-10): timing on an idle host, and why CAT-RRT is slow

Goal: check whether the slow CAT-RRT of the first run (0/16 at 60 s) came
from the host load (2-6 then, 8-14 during the demo). Host: i7-11700KF
(16 threads, up to 5 GHz), no other replication running. Every run used
`--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`, `ROS_MASTER_URI=http://localhost:11674`
and `ROS_DOMAIN_ID=74`. Logs and CSVs are in
`/data/ecervera/replication_scratch/HIRO-group__cat-rrt/rerun/<batch>/`.

### Batches (scenes 3 and 4, 60 s limit)

| Batch | Image / planner | Trials | loadavg before -> after (1/5/15 min) |
|---|---|---|---|
| b1 | `:demo`, CAT-RRT (pinned OMPL fork 053f65c) | 10 + 10 | 0.16 0.08 0.54 -> 1.09 1.02 0.95 |
| b3 | `:paper2023`, ContactTRRT from a16f20ab | 10 + 10 | 2.13 1.88 1.36 -> 1.52 1.75 1.34 (just after an image build) |
| b4 | `:negcost`, pinned code with the cost sign negated | 10 + 10 | 1.98 2.25 1.86 -> 1.64 2.15 1.84 |
| b5 | `:ompl-78b1873`, ContactTRRT from 78b18732 | 10 + 10 | (no record; it ran between b4 and b2 on the idle host) |
| b2 | `:demo`, RRT* 10+10, BIT* 5+4 | | 1.04 1.94 1.78 -> 3.55 3.72 8.32 |
| b2b | `:demo`, BIT* 5+6 more, 3 trials per process | | 1.04 1.24 4.39 (taken after run 1) -> 2.83 3.56 8.20 |
| b6 | `:paper2023` | 50 + 50 | 0.95 1.22 4.37 -> 0.98 1.13 3.95 |
| b7 | `:negcost` | 50 + 50 | 0.98 1.13 3.95 -> 0.97 1.08 3.71 |
| b8 | `:ompl-78b1873` | 50 + 50 | 0.97 1.08 3.71 -> 0.89 1.03 3.50 |

During b2 the bench process held about 20 GB and growing. The 15-min load of
~8 after b2/b2b was probably memory reclaim (see below). I did not start
anything else, and the CAT-RRT batches ran at load ~1-2.

### Results vs paper Table II (S = successes, T = mean time of successful trials, PL = EE path length)

| Scene | Planner | Paper S / T / PL | Rerun S / T / PL |
|---|---|---|---|
| 3 | RRT* | 36/50, 62.9 s, 1.7 m | 9/10, 63.2 s, 1.58 m |
| 3 | BIT* | 50/50, 60.0 s, 3.9 m | 10/10, 62.8 s, 3.10 m |
| 3 | CAT-RRT, pinned (default image) | 50/50, 18.7 s, 1.2 m | **0/10** (all approximate at 60 s) |
| 3 | CAT-RRT, a16f20ab test (2023-05) | | 50/50, 1.2 s, 0.88 m |
| 3 | CAT-RRT, 78b18732 test (2023-06) | | 50/50, 0.6 s, 1.57 m |
| 3 | CAT-RRT, pinned + paper sign | | 50/50, 0.6 s, 0.94 m |
| 4 | RRT* | 31/50, 63.2 s, 1.1 m | 10/10, 62.7 s, 0.92 m |
| 4 | BIT* | 50/50, 60.0 s, 1.8 m | 10/10, 60.0 s, 1.70 m |
| 4 | CAT-RRT, pinned (default image) | 50/50, 15.9 s, 1.2 m | **1/10**, 57.3 s, 2.9 m |
| 4 | CAT-RRT, a16f20ab test | | 50/50, 1.0 s, 0.87 m |
| 4 | CAT-RRT, 78b18732 test | | 50/50, 0.6 s, 1.53 m |
| 4 | CAT-RRT, pinned + paper sign | | 50/50, 0.6 s, 0.99 m |

The 10-trial runs b3/b4/b5 agree with the 50-trial runs (20/20 each,
0.5-1.4 s). On the idle host, the pinned planner ran about 333 tree-extension
iterations/s (about 270 field evaluations/s). The first run measured about
270 iterations/s under load. An idle host therefore made CAT-RRT about 20 %
faster, and it still fails at 60 s.

Per-link depths (mm, max per link per trajectory, mean over successful
trials) for the variants: L3 17-40, L4 56-98, L5-L8 65-115. They are not
lower than the baselines'. In scene 4 every planner shows L2 = 41.0 and
L3 = 163.0: the start/goal configuration already penetrates a sphere, so
these two values do not depend on the planner.

### Investigation

1. **Build and flags.** All catkin packages are built with
   `CMAKE_BUILD_TYPE=Release` (checked in the CMakeCache), and the OMPL fork
   is built with `-DCMAKE_BUILD_TYPE=Release`. This matches
   `install-ws-ubuntu.sh`, which uses Release for catkin, and OMPL defaults to
   Release. The robot model is the same as the authors' (franka_description
   0.10.1 = the franka_ros submodule pin 35e1f65).
2. **Profile.** I took 40 gdb stack samples of the running planner
   (`docker exec --privileged`; perf in the container did not work with the
   6.8 kernel). The breakdown: 38/40 in `ContactPlanner::obstacleFieldCartesian`,
   34/40 in `getLinkToObsVec` (an O(robot points x 768 obstacle points) loop
   that copies the goal point vector in `getAttractPt` for every pair),
   4/40 in mesh `mergeVertices`, and only 2/40 in collision checking.
   About 3.7 ms per field evaluation is the authors' code. A per-core speed
   difference to the paper's i9 cannot turn ~20 000 iterations per 60 s
   into a 16-19 s solve.
3. **Memory leak.** `extractPtsFromModel` clones each link mesh on every call
   and never frees it, so the bench process grows by about 4 GB per minute
   with CAT-RRT and about 8 GB per minute with BIT* (FieldMagnitude cost).
   Batch b2 lost BIT* trials 6-10 (scene 3) and 5-10 (scene 4): the process
   died with exit code -9. I could not read the kernel log, but this is most
   likely the OOM killer. I re-ran the missing BIT* trials with at most
   3 trials per process (b2b). This does not change the per-iteration
   cost much.
4. **Planner version (the cause).** The history of the authors' OMPL fork
   shows that ContactTRRT's transition test changed after the IROS 2023
   submission (March 2023):
   - Up to a16f20ab (2023-05-19): `perLinkTransitionTestCart`. Accept when
     the cost is above the threshold. The threshold starts at 0.001,
     increases by 0.0015 on accept, and decreases by 0.002 on reject.
   - 78b18732 (2023-06-27, "reviving contacttrrt ..."):
     `perLinkTransitionTestJnt`. Reject when cost > threshold. The threshold
     starts at 0 and increases by 0.05 on failure.
   - 053f65c (2023-09-30, the submodule pin): the same test, with +0.0004 on
     failure and -0.0002 on success.

   The paper's Algorithm 1 matches the structure of the Jnt test (pass if
   C[i] < T[i] and lower T; otherwise raise T and reject). However, its
   Eq. 4 defines C = -(v . d) ("lower costs indicating an alignment"), while
   tacbot's `obstacleFieldCartesian` returns +(v . d), and the pinned test
   uses that value unchanged. With the pinned code, motions aligned with the
   desired direction are therefore the ones rejected until the threshold has
   crept up in 0.0004 steps.

   `docker/Dockerfile.paper2023` (layered on `:demo`) swaps only
   `ContactTRRT.{h,cpp}` (build arg `CONTACTTRRT_REF`), or negates the cost
   in the pinned test (`NEGATE_JNT_COST=1`). It then rebuilds OMPL, tacbot
   and the bench, about 5 min. All three variants solve every trial in
   about 1 s.

Conclusion: the disagreement is not caused by host load, build type,
OMPL/MoveIt version or single-thread speed. It comes from the planner code
version. The code pinned in the repository runs a post-submission transition
test with the opposite cost sign to the paper. The paper-era test and the
paper-sign test both give the paper's qualitative result (CAT-RRT 100 %
success, far faster than RRT*/BIT*, which use the full 60 s). Their absolute
times are 15-30x lower than the paper's 16-19 s. The exact configuration that
produced Table II (tacbot and OMPL at the same date, the ω/γ values) is not
recoverable, because tacbot is a single squashed 2024 commit. The result stays
**partial**: the default image does not reproduce the paper, and the variants
reproduce its success rate but not its times.

### How to reproduce the rerun

```
docker build --progress=plain -t osrr/hiro-group__cat-rrt:demo .
docker build -f docker/Dockerfile.paper2023 -t osrr/hiro-group__cat-rrt:paper2023 .
docker build -f docker/Dockerfile.paper2023 --build-arg CONTACTTRRT_REF=78b18732 -t osrr/hiro-group__cat-rrt:ompl-78b1873 .
docker build -f docker/Dockerfile.paper2023 --build-arg CONTACTTRRT_REF=053f65c6 --build-arg NEGATE_JNT_COST=1 -t osrr/hiro-group__cat-rrt:negcost .
# CAT-RRT, paper's 50 trials per scene, 60 s (a few minutes for the variants)
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11674 \
  -e CAT_TRIALS=50 -e BASE_TRIALS=0 -v $PWD/results:/results osrr/hiro-group__cat-rrt:paper2023
# baselines: keep <= 3 trials per container (memory leak in tacbot), repeat as needed
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11674 \
  -e CAT_TRIALS=0 -e BASE_TRIALS=3 -v $PWD/results:/results osrr/hiro-group__cat-rrt:demo
```
