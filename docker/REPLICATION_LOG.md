---
venue: IROS
year: 2025
repo: ZJU-FAST-Lab__seb_naver
url: https://github.com/ZJU-FAST-Lab/seb_naver
commit: 7df8ee2
paper: "SEB-Naver: A SE(2)-based Local Navigation Framework for Car-like Robots on Uneven Terrain"
languages: C++, CUDA, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/sebnaver_demo, docker/patches
base_image: nvidia/cuda:11.1.1-devel-ubuntu20.04
gpu_required: "yes"
data: bundled (two 20 x 20 m terrain point clouds)
demo: "GPU mapping time on the grids of Fig. 6, closed loop with 10 goals, and planning benchmark in the style of Table II on the two bundled maps"
run_command: docker build -t sebnaver:demo . && docker run --rm --gpus all sebnaver:demo
result: partial
result_detail: "Mapping reproduced: 972000 SE(2) cells in 12.4 and 12.1 ms on an RTX 3090 (paper: within 50 ms, GTX 1660). Planner on the bundled maps gets a trajectory for only 36/200 and 7/60 (mountain), 13/200 (node crashed after 37 goals) and 16/60 (rocky) random pairs, mean planning time 231-526 ms (paper 49-57 ms); closed loop reached 3/10 and 6/10 goals, every planned one within 0.03 m. Later runs with the terrain known, the 0.52 rad limit of the paper and another stop test (past 3, delta 1e-4): 90/100 and 89/100 pairs, 150 and 167 ms, 0.72 m/s; closed loop 9/10"
fixes: "OMPL include folder for path_search (issue 2); message packages built first (issues 4, 6); CasADi 3.5.5 with qpOASES and LAPACK; real-robot packages left out; launch file without RViz, goals from a script"
image_size: 9.9 GB
build_minutes: 12
work_minutes: 120
date: "2026-12-24"
---

## Summary

The complete simulation of the repository runs headless in Docker on the GPU: lidar simulator, CUDA mapping, SE(2)
planner, MPC and kinematic car. The mapping speed of Fig. 6 is reproduced. The planning results of Table II are not: on
the two maps in the repository the trajectory optimiser stops with a line-search error for most start/goal pairs, and
is 4 to 10 times slower than in the paper when it converges. With other settings most pairs are planned (see "Why the planner failed"). The 20 benchmark environments of the paper are not
released (issue #8, open), so the two planning experiments are not the same. Result: partial.

## Repository

Catkin workspace. `plan_manage/launch/multi_sim.launch` starts everything; goals come from RViz. Maps:
`processed_map_1.pcd` (launch default, hills from 0.6 to 4.3 m) and `RockyDesertMesh.pcd` (0 to 2.1 m).
The mapping needs CUDA: the package is configured with `ENABLE_CUDA` true, and the planner uses layers that only the
CUDA code computes.

What the simulator covers of the paper:

| Paper | In the repository |
| --- | --- |
| Fig. 6, GPU mapping time, 80-180 cells per side, 8-32 yaw cells | yes, by changing parameters; the CPU baseline [6] is not included, and we found no ray casting in the released CUDA code |
| Table II, planner on 20 environments, 200 start/goal pairs per scenario type | planner yes; environments, start/goal pairs, Xu's and Jian's methods no |
| Fig. 8, comparison with Xu's method on a snowy mountain | no |
| Real-robot experiments (Figs. 1 and 5) | no data |

## Steps

1. Read the paper (text and page images), all eight issues (no pull requests, one branch).
2. Pass criterion, written before the first run and not changed:
   - C1 (Fig. 6): 180 x 180 x 30 = 972000 cells in 50 ms or less on average, all sizes below 100 ms.
   - C2 (Table II): 200 random pairs per bundled map (start and goal free in the distance field, 4-9 m apart, random
     yaw): at least 90 % planned, mean planning time at most 100 ms (`TIME_BUDGET` in `replan_fsm.h`), and
     sum(length)/sum(Tf) within 20 % of the paper's 0.72 m/s.
   - C3 (own threshold, no number in the paper): 8 of 10 goals reached within 0.3 m, tracking error at most 0.10 m.
3. Build (at most 2 jobs). Errors and fixes:
   - `NO_PUBKEY F42ED6FBAB17C654`: the ROS key is binary, so it must be stored as `.gpg`.
   - `WITH_QPOASES requires WITH_LAPACK` and `cannot find -lgfortran` when building CasADi. The MPC uses the
     qpOASES plugin (`mpc.cpp`, `sqpmethod` options), which the README does not mention.
   - `ompl/base/spaces/ReedsSheppStateSpace.h: No such file`: `path_search` ignores the OMPL include folder (issue #2).
   - Undeclared dependencies on the messages of `tank_sdk` (issues #4 and #6): messages are built first.
4. Smoke test, 3 goals: the full loop works; 2 goals got no trajectory.
5. First attempt of the complete demo stopped at once because my benchmark lost its output when the destructor of
   `TerrainAnalyzer` aborted (`boost::lock_error`; the upstream node does the same on shutdown). Fixed in my program.
6. Run 1 (200 pairs per map) and run 2 (60 pairs per map, final image). In run 1 the planner node died with a
   segmentation fault after 37 goals on the rocky map, so the other pairs there could not be planned. For run 2 the
   launch file restarts the node. Both runs use the same random seed, so run 2 repeats the first pairs of run 1.
7. Diagnosis (below), which does not change the verdict.

## Result

Containers with `--cpus=3`, RTX 3090, i7-11700KF, host shared with other jobs. GPU at 51 C at most when sampled.

| Quantity | Paper | Run 1 | Run 2 | Criterion |
| --- | --- | --- | --- | --- |
| Mapping, 972000 cells | within 50 ms (GTX 1660) | 12.44 ms | 12.11 ms | pass |
| Mapping, all 30 sizes | about 3-50 ms (Fig. 6, read from the plot) | 2.12-12.59 ms | 2.15-12.87 ms | pass |
| Mountain map: pairs planned | not given | 36/200 | 7/60 | fail |
| Mountain map: planning time | 49.30 ms | 473.9 ms (median 311) | 526.4 ms (median 352) | fail |
| Mountain map: Tf / length / speed | 11.25 s / 8.13 m / 0.72 m/s | 9.69 / 6.94 / 0.716 | 10.89 / 7.30 / 0.670 | speed pass |
| Rocky map: pairs planned | (paper's second type is Forest) | 13/200, node crashed after 37 goals | 16/60 | fail |
| Rocky map: planning time | 57.42 ms (Forest) | 337.6 ms (median 256) | 231.0 ms (median 194) | fail |
| Rocky map: Tf / length / speed | 12.23 s / 8.63 m / 0.71 m/s (Forest) | 10.67 / 7.48 / 0.701 | 10.03 / 7.38 / 0.736 | speed pass |
| Closed loop: goals reached | no number | 3/10 | 6/10 | fail |
| Closed loop: mean tracking error | no number | 0.038 m | 0.015 m | pass |

Averages of time, Tf and length are over the planned pairs only. Every goal with a trajectory was reached, with a
final error of 0.001 to 0.023 m. The odometry kept its 100 Hz in all runs, so the simulation ran in real time.

```
[mapping] 180 x 180 x 30 = 972000 cells: 12.11 ms (paper, GTX 1660: within 50 ms) -> PASS
[nav] 6 of 10 goals reached within 0.3 m, mean tracking error 0.015 m -> FAIL
[planning] planning_RockyDesertMesh: 16/60 planned, tp 231.0 ms ... l/Tf 0.736 m/s, 8 with gear shifts -> FAIL
[planning] planning_processed_map_1: 7/60 planned, tp 526.4 ms ... l/Tf 0.670 m/s, 6 with gear shifts -> FAIL
[demo] RESULT: FAIL
```

### Why the planner failed in runs 1 and 2 (studied later)

An offline program called the released `PlanManager::process` on saved maps, with 100 random pairs per map and random
seed. The planner is deterministic: the same map and pair always give the same answer.

1. **Our test was too hard.** The robot was placed at a new start and planned after one second of simulated lidar. Only
   2 to 10 % of the cells of the 20 m map were then measured, the rest was filled in from its neighbours. In all later
   tests, except where noted, the mapping gets the whole terrain. (The closed loop also starts with such a map.)
2. **Attitude limits.** The released map accepts 0.786 and 1.571 rad, the paper says 0.52 rad.
3. **Stop test of the optimiser.** `planning.yaml` sets `past: 7`, `delta: 1.0e-6`; the defaults in `config.hpp` are 3
   and 1e-4. With the yaml values L-BFGS needs many more steps, and the attempt is given up when the line search fails.
4. **Gradient.** See below.

Pairs planned offline, two random seeds, mountain + rocky map (400 pairs per cell):

| Terrain known, code and stop test | Limits 0.786 / 1.571 (released) | Limits 0.52 (paper) |
| --- | --- | --- |
| released code, past 7, delta 1e-6 (released) | 179 | 286 |
| released code, past 3, delta 1e-4 | 312 | 389 |
| released code, past 3, delta 1e-3 | 325 | 391 |
| `suggested_fixes.patch`, past 7, delta 1e-6 | 387 | 196 of 200 (one seed) |
| `suggested_fixes.patch`, past 3, delta 1e-4 | 387 | 392 |

Of the pairs whose start and goal are not steeper than 0.52 rad, the released code and settings planned 168 of 357. On
flat terrain every version planned 120 of 120. With lidar maps it was 63 of 240 (released settings, crash corrected).

Mean planning time per map and seed, limits 0.52, load of the computer 7 to 20, so not a clean timing: 469 to 655 ms with the
released stop test, 145 to 202 ms with (3, 1e-4), 57 to 84 ms with (3, 1e-3). The last one is close to the 49 and
57 ms of the paper. We do not know which values the paper used.

In the real nodes (terrain known, 100 pairs per map, seed 0; load about 8 to 14):

| | Released settings | 0.52 rad, past 3, delta 1e-4 (`SETTINGS=alt`) | Paper (other maps) |
| --- | --- | --- | --- |
| Mountain map: planned | 48 of 100 | 90 of 100 | - |
| Mountain map: time, mean (median) | 287.7 ms (252.2) | 149.9 ms (118.0) | 49.30 ms |
| Mountain map: Tf / length / speed | 10.13 s / 7.57 m / 0.748 m/s | 12.39 s / 8.91 m / 0.719 m/s | 11.25 s / 8.13 m / 0.72 m/s |
| Rocky map: planned | 39 of 100 | 89 of 100 | - |
| Rocky map: time, mean (median) | 435.0 ms (344.5) | 167.4 ms (138.5) | 57.42 ms (Forest) |
| Rocky map: Tf / length / speed | 9.65 s / 7.56 m / 0.783 m/s | 12.50 s / 9.02 m / 0.722 m/s | 12.23 s / 8.63 m / 0.71 m/s (Forest) |
| Closed loop (simulated lidar), goals reached | 5 and 4 of 10 (two runs) | 9 of 10 (one run) | - |
| Closed loop, mean / largest tracking error | 0.027 / 0.655 m (first run) | 0.013 / 0.173 m | - |

The two sets of pairs differ, because the start and goal must be free on the map in use. Of the 21 pairs that failed with
0.52 rad, 15 had no path in the search ("No path"), 3 failed in the optimiser, and 3 in both. With the simulated lidar for one second and `SETTINGS=alt`, only 21 of 60 and 20 of
60 pairs were planned, so the map matters most there.

### Gradient of the optimiser

- `Trajopt_alm.hpp:718-723` reads the gradients of the slope terms, but the limits of speed, acceleration and curvature
  do not use them (and the curvature gradient lacks a square of the slope factor). Compared with finite differences on
  60 random states per map, the relative error of the gradient was 9.4 % on the mountain map (median, at most 47 %) and
  4.4 % on the rocky map (43 %). With the terms it was 0.13 % and 0.06 %. On flat terrain it is 4e-7 for both.
- The yaw axis has 32 cells of 0.2 rad, 6.4 rad in total, more than a turn. Between 0 and 0.1 rad `SE2Grid.hpp` takes the
  wrong neighbour, so the interpolated terrain jumps at yaw 0.1 (median 0.004, at most 0.057 in `zbx`).
- Pairs planned with the released settings (of 400): released 179, slope terms 303, slope terms and yaw 387.
- `getLinearInterpolatedGrad` for 2-D layers exchanges the two row weights in the x gradient of the distance field
  (finite differences: median error 0.024, 0 after the change). It made no clear difference to the planning and it is not in the patch.
- `Trajopt_alm.hpp:600` sets the constraint index back to 0 for each segment, and the risk constraint (line 884) has no
  `uneqc_idx++`. Correcting both changed neither the number of planned pairs (176 of 400) nor the few samples above the
  curvature limit.
- `esdfWei` is 0.1 and `penaWei` 1000. With the limits 0.52, the centre of the car crossed cells marked as obstacle in 55 of 286 planned
  trajectories; with `esdfWei` 10 in 8 of 151 (one seed; 34 of 146 with 0.1 and the same seed).

### Crash of the planner node

- When the optimiser asks for a point outside the map, `SE2Grid::boundPos` moves it inside by about 2e-15 m, which is lost in rounding. The index is then not set, and
  the node aborts or reads outside the array. Found with a debugger; it no longer happens with 1e-6 (80 pairs).
- A second crash is left: with the patch the node died once in 120 pairs, just after the optimiser reported "The
  function value became NaN or Inf". The released code also died twice in its 200 pairs. Not traced.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__seb_naver.git
cd ZJU-FAST-Lab__seb_naver
docker build -t sebnaver:demo .
docker run --rm --gpus all sebnaver:demo              # runs 1 and 2: all, about 40 min; ends with FAIL
```

The files next to this log are a newer version. Its default run takes about 5 minutes; `planning` now uses the known
terrain, `lidar` is the test of runs 1 and 2, `-e SETTINGS=alt` selects the second column above, and
`--build-arg PATCH=suggested_fixes` builds with the patch. The limits of the criteria are the same.

## Limitations / notes

- Maps, start/goal pairs, and therefore lengths and difficulty differ from the paper's; Xu's and Jian's planners were not run.
- The planning benchmark places the robot by publishing its odometry and uses a 20 m local map (upstream 10 m; the 20 m
  value is a comment in `elevation_map_gpu.yaml`) so that goals up to 9 m away fit. The closed loop uses the upstream 10 m.
- A pair counts as failed after 4 s without a trajectory; the planner retries by itself during that time.
- Mapping times are for about 6000 lidar points per scan, on a faster GPU than the paper's.
- The released state machine plans once per goal; the replanning branch is commented out in `replan_fsm.cpp`.
- No CPU-only path. An NVIDIA GPU is required.

## Reviewer note (2026-12-24)

- Counted again from the raw tables: 36 of 200 and 13 of 200 pairs in run 1, 7 of 60 and 16 of 60 in run 2; 3 and 6 of
  10 goals in the closed loop. In run 1, goal 8 arrived within 0.01 m, but with a tracking error of up to 0.71 m on the way.
- The planner was compiled with `-O3`. The computer was shared (load 14 to 22 on 16 threads in runs 1 and 2).
- The settings of the second column were chosen after looking at the results, so they explain the difference but are
  not an independent test.
- `partial`: the mapping time of Fig. 6 is reproduced on a faster card; Table II is not, and its environments are not public.
