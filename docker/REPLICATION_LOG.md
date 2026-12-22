---
venue: IROS
year: 2024
repo: NKU-MobFly-Robotics__GVP-MREP
url: https://github.com/NKU-MobFly-Robotics/GVP-MREP
commit: f5865b9
paper: "Fast and Communication-Efficient Multi-UAV Exploration Via Voronoi Partition on Dynamic Topological Graph"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/make_headless.py, docker/monitor.py, docker/evaluate.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: optional
data: bundled (Gazebo worlds maze4 = Small Maze, maze3 = Large Maze)
demo: "headless Gazebo 11 + the authors' modified RotorS: 3 UAVs with depth cameras explore the Small Maze for 140 s; time to 95 % coverage and the authors' own communication and timing counters are compared with Table I"
run_command: docker build --progress=plain -t osrr/nku-mobfly-robotics__gvp-mrep:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/nku-mobfly-robotics__gvp-mrep:demo
result: partial
result_detail: "Small Maze, 3 UAVs, 5 trials on 3 CPU cores: 95 % coverage in 89.2 +- 8.9 s (Table I: 94.5 +- 6.1 s), but cooperation traffic 1.49 MB (paper 2.32) and mapping traffic 0.60 MB (paper 1.69) miss the 30 % limits set before the first run, so [demo] RESULT: FAIL (0/5); planning 4.60 ms (paper 3.39); 5 UAVs 71.6 s (paper 69.8), Large Maze with 3 UAVs 167.3 s (paper 202.6); 10 UAVs too slow for 3 cores; RACER baseline not run"
fixes: snapshots.ros.org apt source (403) replaced by packages.ros.org; RotorS built without the HIL, rqt and meta packages (no mavros needed); headless launch files generated from the upstream ones (no RViz, no Gazebo GUI); statistics directory /home/charliedog/... redirected by parameter; Gazebo depth cameras rendered on the GPU through Xvfb + VirtualGL/EGL; own monitor and evaluator that read the authors' statistics files
image_size: 5.0 GB
build_minutes: 10
work_minutes: 105
date: "2026-12-22"
---

## Summary

GVP-MREP builds on ROS Noetic without source changes and runs headless on 3 CPU cores. In the Small
Maze with 3 UAVs, every one of the 5 judged trials explored the whole maze. The mean time to 95 %
coverage was 89.2 ± 8.9 s, against 94.5 ± 6.1 s in Table I. The team communicated less than Table I
says: 1.49 MB against 2.32 MB for cooperation, and 0.60 MB against 1.69 MB for mapping. The criterion
written before the first run also covers these two volumes, so all 5 trials and the demo are FAIL.

The difference in mapping volume looks like a different way of counting, not a different behaviour
(see Observations). Only the proposed method was run. RACER, the baseline, is not in the repository.

## Repository

- `Exploration/murder_swarm`: one planner node per UAV, and `ground_node`, which merges the submaps.
  `multiDTG`: the multi-robot topological graph. `graph_partition`: the graph Voronoi partition.
- `Mapping`, `Trajectory` (MINCO), `Communication` (messages, byte counters, bridge, worlds),
  `data_statistics` (timers and counters written to text files).
- The simulator is a separate repository, `NKU-UAVTeam/rotors-modified` (commit 0b4ee04).
- The code is newer than the paper: first public code 2024-09-16, a jerk constraint on 2024-09-30,
  and a trajectory optimiser change on 2026-03-25. In issue 5 the author says that
  the code went through several rounds of changes and that parameters were tuned in later updates.
- The branch `lite_sim` (3 commits ahead of `main`) contains crash fixes that `main` lacks, together
  with a light simulator and changes to the statistics. It was read, not run. Its new node
  `bw_statistic` multiplies the job, state and map messages by the number of UAVs, with the comment
  "other drones + ground station".

## Steps

1. Read the paper (arXiv 2408.05808; Table I also checked on the page image) and issues 1, 2, 3, 5.
2. **Target and criterion, written before the first run.** Table I, "Proposed", Small Maze, 3 UAVs.
   A trial passes if the ground station's merged map reaches 95 % coverage within 113.4 s
   (1.2 x 94.5 s) AND cooperation is within 30 % of 2.32 MB AND mapping within 30 % of 1.69 MB, both
   at that moment. Overall, the means of at least 5 trials must meet the same limits. A trial is
   valid if the Gazebo real-time factor is about 0.95 or more. 95 % coverage is 2252 m³, that is
   0.95 x 2370 m³, the level at which the curves of Fig. 7(c) flatten. Cooperation is the sum of the
   bytes received by the UAVs. Planning times are reported but not judged (shared host).
3. The real-time factor matters because the planner and the command node follow trajectories in wall
   time (`traj_exc_node.cpp:93`). The author asks for more than 0.95 in issue 3.
4. Dockerfile: `apt-get update` fails on the base image (`snapshots.ros.org`, 403), so the ROS source
   is switched to `packages.ros.org`. Both README workspaces then compile without errors (`-j3`).
5. `docker/make_headless.py` writes a copy of the upstream launch file without RViz and the Gazebo
   window, and redirects the statistics directory. All other parameters are the upstream ones.
6. Run 1 (one trial): time passed, both volumes failed. The criterion was kept. In the evaluator only
   the window of the real-time factor changed (it had included the start of Gazebo), and end-of-run
   volumes were added as extra output.
7. Run 2: the 5 judged trials. Runs 3 to 6: other settings, for comparison only.
8. Run 7 tried to give 10 UAVs a slower wall clock with libfaketime (0.25x). The ROS timers stalled and
   nothing was explored, so the run was stopped and the option removed.
9. Run 8: one trial with Mesa software rendering. It works, but Gazebo reaches only 0.84 times real
   time (95 % coverage after 119.5 s).
10. The image was rebuilt from the final files and checked with one default trial (run 9): 100.5 s, 1.61 MB
    and 0.61 MB, FAIL as before.

All containers were limited to 3 CPU cores, on a host shared with other jobs.

## Result

Judged set (run 2, `VIS_MODE=false`, the upstream default). The real-time factor was 1.00 in all.

| Small Maze, 3 UAVs | Paper, Table I | Ours, mean ± std (5 trials) | Trials |
| --- | --- | --- | --- |
| Time to 95 % (s) | 94.5 ± 6.1 | 89.2 ± 8.9 | 100.4, 95.4, 81.5, 89.4, 79.4 |
| Cooperation (MB) | 2.32 ± 0.20 | 1.49 ± 0.12 (-36 %) | 1.64, 1.57, 1.39, 1.52, 1.35 |
| Mapping (MB) | 1.69 ± 0.06 | 0.60 ± 0.03 (-65 %) | 0.65, 0.58, 0.57, 0.59, 0.57 |
| Partition (ms) | 0.17 | 0.11 | 0.11, 0.12, 0.11, 0.11, 0.11 |
| Planning (ms) | 3.39 | 4.60 | 4.96, 4.54, 4.34, 4.58, 4.57 |

Run 1, before the judged set, gave 80.4 s, 1.38 MB, 0.58 MB and 6.41 ms.

```
[trial] maze4_3uav_1: FAIL  t95=100.4 s (paper 94.5, limit 113.4)  cooperation=1.64 MB (paper 2.32)  mapping=0.65 MB (paper 1.69)  partition=0.11 ms (paper 0.17)  planning=4.96 ms (paper 3.39)
[trial] maze4_3uav_1: volume 2370 m^3 at the end (target 2252)  real-time factor 1.00 (min over 5 s 1.00)  sim time at t95 121.8 s  path 118/115/111 m  fell/flipped: none  died: none
...
[demo] RESULT: FAIL (0/5 trials passed)
```

"sim time at t95" is about 21 s ahead of the other clock because Gazebo's clock does not start at
zero when the nodes start; the two run at the same rate.

Other settings (not judged):

| Setting | Time to 95 % (s), ours / paper | Cooperation (MB), ours / paper | Mapping (MB), ours / paper | Real-time factor |
| --- | --- | --- | --- | --- |
| Small, 3 UAVs, `VIS_MODE=true` | 99.5, 89.7, 83.7 / 94.5 | 1.60, 1.52, 1.38 / 2.32 | 1.27, 1.23, 1.13 / 1.69 | 1.00 |
| Small, 5 UAVs | 77.0, 63.8, 73.9 / 69.8 | 3.76, 3.26, 3.60 / 5.79 | 0.65, 0.62, 0.65 / 2.56 | 0.93-0.96 |
| Small, 10 UAVs (invalid, too slow) | 102.6, 90.0 / 57.4 | 11.31, 10.15 / 21.72 | 0.74, 0.72 / 5.91 | 0.36-0.39 |
| Small, 3 UAVs, `RENDER=cpu` (too slow) | 119.5 / 94.5 | 1.67 / 2.32 | 0.62 / 1.69 | 0.84 |
| Large, 3 UAVs | 152.5, 184.7, 164.6 / 202.6 ± 14.5 | 2.74, 3.17, 2.97 / 4.44 | 1.33, 1.57, 1.32 / 3.78 | 1.00 |

The Large Maze target is 4512 m³ (0.95 x 4750 m³, from Fig. 7(d)). In the first Large Maze trial UAV 3
dropped from 2.4 m to 0.14 m at 58 s, tilted by up to 64°, and flew on. The three trials explored
4737-4751 m³.

### Observations

- **Mapping volume.** In this code only the ground station receives map messages, so its counter is
  the volume of the whole team. It barely changes with the team size (0.60 MB for 3 UAVs, 0.64 MB for
  5). Table I divided by the number of UAVs is nearly constant too: 0.56, 0.51 and 0.59 MB in the
  Small Maze. The table would fit if it counts each map message once per UAV. In issue 5 the author
  says the table gives totals and multiplies a user's 0.613 MB by 3. The Large
  Maze agrees: the table divided by 3 is 1.26 MB, and our counter gave 1.41 MB on average.
- **Cooperation volume.** Adding the bytes that the ground station receives gives 2.24 MB, and
  counting the UAVs until 140 s, instead of until 95 % coverage, gives 2.14 MB; both are close to 2.32 MB. Which of them, if either,
  the paper used is not known. With the ground station included, the Large Maze gives 4.44 MB (4.44 in
  the table), but 5 UAVs in the Small Maze give 4.42 MB (5.79). These figures were computed after the FAIL and do not change it.
- **Collision.** In trial 4 of run 2, UAVs 1 and 3 came within 0.39 m of each other (centre to
  centre) 14 s after the start, and UAV 1 dropped to 0.12 m before flying on. The author mentions
  occasional collisions in issue 3.
- **10 UAVs** do not fit in 3 cores: Gazebo ran at 0.4 times real time and 9 and 3 UAVs fell.
- `spawn_firefly<i>` sometimes exits with code 1 although the UAV is spawned and flies.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NKU-MobFly-Robotics__GVP-MREP.git
cd NKU-MobFly-Robotics__GVP-MREP
docker build --progress=plain -t osrr/nku-mobfly-robotics__gvp-mrep:demo .
mkdir -p <out> && chmod a+w <out>
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e TRIALS=5 \
    -v <out>:/out -e OUT_DIR=/out osrr/nku-mobfly-robotics__gvp-mrep:demo
```

Options: `WORLD=maze4|maze3`, `DRONES=1..10`, `VIS_MODE=true`, `RENDER=cpu`. A
trial takes about 2.6 minutes in the Small Maze. The demo ends with FAIL, as described above.

## Limitations / notes

- RACER, the paper's baseline, was not run, so the paper's comparison (18-38 % faster, about 95 %
  less communication) is not checked. The author shared RACER's launch and parameter files in issue 5,
  not its code.
- The paper uses 10 trials per setting; here 5 for the judged setting and 1 to 3 for the others.
- The coverage reference (2370 m³) was read from a figure. Our final volumes were 2363-2370 m³.
- The ground station's map lags the UAVs' maps, since a submap is sent only when nearly complete.
- Without a GPU the demo runs, but below the real-time factor that the author asks for.

## Reviewer note (2026-12-22)

- The times, volumes and planning times of the 5 judged trials and of the other settings agree with the trial lines of the runs; the paper values agree with Table I.
- The counting explanation for the mapping volume is supported by the author: in issue 5 they answer that the statistics of the table are totals and that another user's 0.613 MB times 3 roughly gives the 1.69 MB. Our 0.60 MB is the same figure as that user's; times 3 it is 1.79 MB, within 6 % of the table. The criterion did not foresee this, so the verdict stays FAIL.
- `partial`: the exploration time is reproduced for 3 and 5 UAVs, the cooperation volume is 36 % lower for a reason not established, and RACER, the baseline on which the paper's claims rest, was not run. Five trials instead of ten.
