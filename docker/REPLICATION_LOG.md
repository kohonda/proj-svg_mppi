---
venue: ICRA
year: 2024
repo: kohonda__proj-svg_mppi
url: https://github.com/kohonda/proj-svg_mppi
commit: f4fb7b7
paper: "Stein Variational Guided Model Predictive Path Integral Control: Proposal and Experiments with Fast Maneuvering Vehicles"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile works (base dev image only; simulator runs in a second image src/simulator/Dockerfile driven by GUI scripts)
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/summarize.py
base_image: svg-mppi:latest (upstream Dockerfile, FROM ros:noetic-ros-base-focal)
gpu_required: "no"
data: bundled (Berlin map, reference paths, F1TENTH gym)
demo: headless paper obstacle-avoidance benchmark (F1TENTH gym, Berlin map, 5 random static obstacles per lap) with the upstream eval node; svg_mppi and forward_mppi baseline
run_command: docker build -t svg-mppi:latest . && docker build -f docker/Dockerfile.demo -t svg-mppi:demo . && docker run --rm --cpus=3 -e "DEMO_MODES=svg_mppi forward_mppi" -e DEMO_TRIALS=20 svg-mppi:demo
result: partial
result_detail: "20 laps each, 5 obstacles: svg_mppi 65% success / 10% collision (paper 84% / 4%), forward_mppi cov 0.025 40% / 15% (paper 46% / 13.6%); ranking reproduced, svg_mppi below paper on 3 CPUs (solve ~30 ms vs 11 ms)"
fixes: run simulator and controllers in one headless image (no gnome-terminal/xdotool/second container); extra ROS deps (pcl_ros, voxel_grid, laser_geometry, grid_map filters/loader); pip 23.0.1 + setuptools 65.5 pinned so gym==0.19.0 installs; symlink /catkin_ws/src/f1tenth_gym_ros for hard-coded waypoints_path; OMP_WAIT_POLICY=PASSIVE under CPU quota; thread_num set to CPU quota
image_size: 5.6 GB (5.15 GB upstream base)
build_minutes: 5
work_minutes: 75
date: "2026-12-14"
---

## Summary

SVG-MPPI (ROS 1 Noetic, C++/OpenMP, CPU only) builds and runs headlessly in Docker. The upstream `Dockerfile` builds unchanged; `docker/Dockerfile.demo` layers the bundled F1TENTH gym simulator and the catkin workspace on top of it, and `docker/demo/run_demo.sh` replaces the GUI-based `script/eval.sh` (gnome-terminal, xdotool, a second simulator container) with a single self-terminating run of the paper's obstacle-avoidance evaluation using the upstream eval node. With 20 laps per controller on 3 CPUs, SVG-MPPI reached 65% lap success / 10% obstacle collision rate versus 40% / 15% for the best forward-MPPI baseline: the ranking of the paper holds, but SVG-MPPI is clearly below the paper's 84% / 4% (100 laps, 12 threads). Result: **partial**.

## Repository

- `src/mppi_controller` (forward/reverse MPPI, SV-MPC, SVG-MPPI), `local_costmap_generator`, `reference_sdf_generator`, `reference_waypoint_loader`, `racecar_model`, custom msgs.
- `src/simulator`: ROS package `f1tenth_gym_ros` + bundled `f1tenth_gym` (gym==0.19.0, numba). Berlin map already in `src/simulator/maps`.
- `src/eval`: `eval.py` (per-trial reset with seeded random static obstacles, success/collision/timeout, writes CSV), `log/` with the paper's results (`obstacle_avoidance/result.txt`, `path_tracking/result.txt`).
- `script/eval_all.sh` runs the full paper evaluation through gnome-terminal windows, xdotool and `docker run --net=host` of the simulator image.

## Steps

1. Read README, Makefile, Dockerfiles, scripts and eval node. The upstream `Dockerfile` only provides a ROS Noetic dev environment (workspace mounted at runtime); the simulator lives in a second image built by `src/simulator/build_docker.sh` (which also runs `docker image prune --force`, not used here).
2. `docker build --build-arg USER_ID=1000 --build-arg GROUP_ID=1000 -t osrr/kohonda__proj-svg_mppi:upstream .` -> OK in ~4 min (5.15 GB).
3. Wrote `docker/Dockerfile.demo` (ARG `BASE_IMAGE`): extra ROS packages needed by the catkin packages (pcl_ros, pcl_conversions, laser_geometry, voxel_grid, grid_map_filters/loader/cv, tf); `pip 23.0.1`, `setuptools 65.5.0`, `wheel 0.38.4` before `gym==0.19.0` (its setup.py is rejected by current pip/setuptools); `pip install /opt/f1tenth_gym` (numpy downgraded to 1.22.0, numba 0.58.1); `catkin build -j3 -p3` Release -> all 10 packages built (~40 s).
4. First run: `FileNotFoundError: '/catkin_ws/src/f1tenth_gym_ros/maps/opp_ref_path.csv'` - `src/simulator/params.yaml` hard-codes the path of the upstream simulator image. Fix: symlink `/catkin_ws/src/f1tenth_gym_ros -> /workspace/src/simulator` in the image.
5. Second run: the stack ran but `/drive` came at ~3 Hz and `calculation_time` was ~320 ms (paper 11 ms). Cause: under `--cpus=3`, spin-waiting OpenMP threads of mppi_controller, reference_sdf_generator and local_costmap_generator starve each other in the CFS quota (and `nproc` reports 16). Fix: `ENV OMP_WAIT_POLICY=PASSIVE` and `thread_num` set from the cgroup CPU quota -> ~35 Hz control, solve 18-60 ms (mean ~30 ms).
6. Short 2-trial check: 2/2 laps, 0 collisions. Then 20 trials of svg_mppi and forward_mppi (steer_cov 0.025, the best baseline of the paper). A first attempt of this run was terminated externally after 11 trials (container got SIGTERM, cause not found, no docker events); rerun completed (~40 min, ~50 s per lap).
7. All containers run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=74` (ROS 1 ignores the domain; the container has its own network namespace and roscore), builds with `-j3 -p3`.

## Result

```
[demo] modes=svg_mppi forward_mppi trials=20 obstacles=5 threads=3 out=/results
[WARN] Evaluation finished.   Trial num: 20   Success num: 13   Collision num: 10 / 100   Not goal num: 0   (svg_mppi)
[WARN] Evaluation finished.   Trial num: 20   Success num: 8    Collision num: 15 / 100   Not goal num: 0   (forward_mppi)
[demo] mode           trials  success%  collision%   timeout     mean_ms      max_ms
[demo] forward_mppi       20      40.0        15.0         0       33.06      342.86
[demo] svg_mppi           20      65.0        10.0         0       30.37       59.44
[demo] paper reference (100 trials, 5 obstacles): success% / collision%
[demo]   svg_mppi          84.0       4.0
[demo]   sv_mpc            57.0      12.4
[demo]   reverse_mppi      25.0      24.8
[demo]   forward_mppi      46.0      13.6
[demo] RESULT: PASS
```

SVG-MPPI beats forward MPPI on both metrics, as in the paper; forward MPPI is close to the paper (40% vs 46%), SVG-MPPI is ~19 points below (65% vs 84%, collisions 10% vs 4%). PASS threshold is svg_mppi success >= 50%.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/kohonda__proj-svg_mppi.git
cd kohonda__proj-svg_mppi
docker build -t svg-mppi:latest .
docker build -f docker/Dockerfile.demo -t svg-mppi:demo .
# default: svg_mppi, 10 laps, 5 obstacles (~10 min)
docker run --rm --cpus=3 svg-mppi:demo
# as in this log, keeping CSVs in <results> (must be writable by uid 1000):
docker run --rm --cpus=3 -e "DEMO_MODES=svg_mppi forward_mppi" -e DEMO_TRIALS=20 \
  -v <results>:/results -e DEMO_OUT=/results svg-mppi:demo
```
Other options: `DEMO_OBSTACLES=0` (path-tracking benchmark), `DEMO_THREADS`, `DEMO_FORWARD_STEER_COV`, `DEMO_MIN_SUCCESS`. On a host with more cores, more CPUs (and `DEMO_THREADS=12` as in the upstream config) should bring the solve time closer to the paper's.

## Limitations / notes

- Only 20 laps per controller (paper: 100), and only svg_mppi and forward_mppi (cov 0.025); sv_mpc, reverse_mppi, the ablations and the path-tracking table were not run (each 100-lap set takes ~80 min at ~50 s per lap).
- With 3 CPUs and 3 OpenMP threads (paper config: 12) the SVG-MPPI solve time is ~30 ms, above the 25 ms control period, versus 11 ms in the paper; this probably explains part of the lower success rate. The simulator steps once per drive command, so slower control mainly changes the asynchronous timing of the costmap/SDF inputs. The README itself notes results vary slightly because the ROS simulation is asynchronous; we also saw lap outcomes differ between runs with the same seed.
- Upstream eval quirk: `eval.py` never clears `_calculation_time_per_lap`, so `mean/max_calculation_time` in the CSV are cumulative over all previous laps (not per lap).
- `OMP_WAIT_POLICY=PASSIVE` is essential under a Docker CPU quota; without it the control loop fell to ~3 Hz.
- No upstream file was modified; the Berlin map in `src/simulator/maps` is identical to `data/map/berlin`.
