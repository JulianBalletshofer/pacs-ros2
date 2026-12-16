---
venue: ICRA
year: 2026
repo: JulianBalletshofer__pacs-ros2
url: https://github.com/JulianBalletshofer/pacs-ros2
commit: 2b6e272
paper: "From Demonstrations to Safe Deployment: Path-Consistent Safety Filtering for Diffusion Policies"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: Dockerfile not used (interactive dev container with X11/host network/privileged; sara-shield submodule uses an ssh URL and does not compile without ruckig pro)
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/pacs_path_consistency_demo.cc, docker/demo/CMakeLists.txt, docker/demo/ros_closed_loop_check.py, docker/shim/ruckig/trackig.hpp
base_image: ros:humble
gpu_required: "no"
data: synthetic
demo: sara-shield-pacs ctest; Panda nominal vs PACS vs non-path-consistent shield with a dummy human hand entering for 3 s; closed-loop ROS 2 safety_shield_node check
run_command: docker build --progress=plain -f docker/Dockerfile.demo --build-arg JOBS=3 -t osrr/julianballetshofer__pacs-ros2:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=18 osrr/julianballetshofer__pacs-ros2:demo
result: partial
result_detail: "ctest 197/197 passed; PACS brakes for the human (825 unsafe cycles, goal 2.56 s later) with max deviation 2.0e-7 rad from the nominal path vs 2.7e-2 rad for the non-path-consistent baseline; ROS node closed loop brakes 1.07 to 0.004 rad/s and reaches goal; diffusion-policy task-success results not reproducible (no policy/sim code, ruckig pro)"
fixes: clone sara-shield-pacs over https at submodule commit f644936; empty shim for ruckig-pro header ruckig/trackig.hpp; replace pro-only Ruckig(dofs, dt, max_waypoints) constructor by Ruckig(dofs, dt) (multi-waypoint trajectories unsupported); no set -u in demo script (ROS setup scripts)
image_size: 1.67 GB
build_minutes: 5
work_minutes: 45
date: "2026-12-16"
---

## Summary

The repository is the ROS 2 wrapper of PACS; the safety filter itself is the C++
library sara-shield-pacs (git submodule). The library and the ROS 2 workspace build
in a ROS 2 Humble container after two small fixes for the missing commercial
ruckig pro. All 197 GTest unit tests of the library pass. A synthetic scenario on
the Panda (human hand entering the workspace for 3 s) shows the paper's key
property: the path-consistent shield slows the robot down along the intended
path (deviation 2e-7 rad, i.e. numerically zero), while the non-path-consistent
baseline leaves it (2.7e-2 rad). The ROS node in closed loop also brakes and
reaches the goal. The paper's quantitative results (task success with diffusion
policies in simulation and real HRI experiments) cannot be reproduced: the repo
contains no policy, no simulator and no evaluation code. Result: partial.

## Repository

- `ros2_ws/src/safety_shield_node` (C++ node, Panda/UR3/Schunk/RobCo configs, URDF, RViz, launch),
  `human_motion_tracker` and `simple_goal_publisher` (dummy Python publishers).
- `external/sara-shield` submodule (empty in the checkout; ssh URL) ->
  github.com/JulianBalletshofer/sara-shield-pacs @ f644936 with SaRA, ruckig v0.15.3
  (open-source), spdlog, yaml-cpp, pybind11.
- `docker/` upstream dev environment (interactive, privileged, X11, ROS_DOMAIN_ID=37).
- No diffusion policy, no training code, no pretrained weights, no benchmark.

## Steps

1. Read README, the node and the shield library. The upstream Dockerfile is an
   interactive dev environment (sara-shield built into a named volume by
   `docker/run`, X11, `--privileged --network=host`), so it was not used for the
   headless demo; `docker/Dockerfile.demo` was written instead (ros:humble; all
   builds with `-j3` / `--parallel-workers 3`, `MAKEFLAGS=-j3`; container run with `--cpus=3`
   and `-e NVIDIA_VISIBLE_DEVICES=void`, CPU only).
2. sara-shield-pacs cloned over https and checked out at the submodule commit.
3. Build error 1: `planning_utils_ruckig_pro.h:19: fatal error: ruckig/trackig.hpp: No such file or directory`
   (ruckig pro header, nothing from it is used) -> empty shim `docker/shim/ruckig/trackig.hpp`
   copied into the ruckig include dir.
4. Build error 2: `no matching function for call to 'ruckig::Ruckig<0>::Ruckig(const size_t&, const double&, const size_t&)'`
   (constructor only exists in ruckig pro / with the cloud client) -> `sed` in the
   Dockerfile to `Ruckig(DOFs, sample_time)`. Single goals are unaffected; requests
   with intermediate waypoints will be rejected by open-source ruckig (as upstream
   documents, ruckig pro is required for them). The Ruckig cloud API was not enabled.
5. Library (with tests), ROS workspace (3 packages) and the demo program build (~5 min).
6. First run: `AMENT_TRACE_SETUP_FILES: unbound variable` because of `set -u` in the
   demo script -> removed.
7. Demo:
   - ctest of sara-shield-pacs;
   - `pacs_path_consistency_demo`: real `SafetyShield` class (SSM mode, Panda configs
     of this repo, 2 ms cycle), start q=[0,0,0,-1.5,0,1.5,0], goal
     q=[0.9,0.5,-0.4,-1.0,0.4,1.9,0.6] as a stand-in for a policy action chunk; the
     left hand of the dummy human is at (0.75,0.35,0.45) m for t in [1,4) s, otherwise far away.
     Three runs: nominal (no human), PACS (default path-consistent), non-PC
     (`setNonPathConsistent()`); deviation = max over executed configurations of the
     joint-space distance to the nominal path polyline;
   - `ros_closed_loop_check.py`: starts `safety_shield_node` (panda params, no RViz),
     publishes human measurements (hand at (0.6,0.3,0.45) m for t in [3,6) s) and one
     goal, records `desired_joint_states` and `safety_flag`.

## Result

```
[demo] 1/3 sara-shield-pacs unit tests
100% tests passed, 0 tests failed out of 197
[demo] ctest: PASS
[demo] 2/3 path-consistency check of the shield library
[pacs] nominal  reached_goal=1 t_goal=2.972 s unsafe_cycles=0 min_speed_with_human=0.0000 rad/s max_dev_from_nominal_path=0.000000 rad
[pacs] pacs     reached_goal=1 t_goal=5.534 s unsafe_cycles=825 min_speed_with_human=0.0993 rad/s max_dev_from_nominal_path=0.000000 rad
[pacs] non_pc   reached_goal=1 t_goal=4.262 s unsafe_cycles=1501 min_speed_with_human=0.0000 rad/s max_dev_from_nominal_path=0.026996 rad
[pacs] CHECK nominal reaches goal without intervention, PACS brakes for the human (825 unsafe cycles, 2.56 s slower) and stays on the nominal path (dev 2.03e-07 rad; non-path-consistent baseline dev 2.70e-02 rad): PASS
[demo] 3/3 closed-loop ROS 2 check (ROS_DOMAIN_ID=18)
[ros] received 12475 desired_joint_states, 12475 safety flags (883 unsafe, 883 while human close)
[ros] speed before human 1.066 rad/s, min speed while human close 0.0044 rad/s, final distance to goal 0.00000 rad
[ros] CHECK node moves, brakes when the human is close and reaches the goal: PASS
[demo] RESULT: PASS
```

(nominal `min_speed_with_human` is 0 because the nominal run has already reached
the goal; it never sees the human.)

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JulianBalletshofer__pacs-ros2.git
cd JulianBalletshofer__pacs-ros2
docker build --progress=plain -f docker/Dockerfile.demo --build-arg JOBS=3 -t osrr/julianballetshofer__pacs-ros2:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=18 osrr/julianballetshofer__pacs-ros2:demo
# keep CSV trajectories: add -e DEMO_OUTPUT_DIR=/out -v <dir>:/out (dir writable by uid of user 'demo')
```

## Limitations / notes

- No diffusion policy is part of this repository (no weights, no training, no
  simulator), so the paper's task-success numbers (+68 % sim, +37 % real vs CBF
  filters; +28 % trajectory- vs per-action filtering) cannot be checked. The policy
  was replaced by a synthetic joint-space goal; no network was run or trained.
- The CBF baseline of the paper is not in the code; the comparison here is against
  the library's own non-path-consistent mode. In this one scenario the baseline
  reached the goal earlier (4.26 s vs 5.53 s) but left the nominal path, which is
  the effect PACS is designed to avoid (OOD states for the policy).
- Multi-waypoint action chunks (`goal_trajectory_joint_states`) need ruckig pro;
  with open-source ruckig they are rejected, so only single-goal trajectories were tested.
- The 1 kHz real-time claim was not measured (the Panda config runs at 2 ms; the
  container is CPU-limited to 3 cores).
- Hardware experiments (Franka/Schunk/RobCo with motion capture) not reproducible.

## Reviewer note (main session, 2026-12-16)
Partial confirmed. The safety-shield library's tests pass (197/197). In a synthetic single-goal scenario the PACS filter brakes for a dummy human and stays on the nominal path (deviation 2e-7 rad, against 2.7e-2 rad for the library's non-path-consistent mode); the ROS node closed loop also works. But the repo has no diffusion policy, weights, simulator or evaluation code, so the paper's task-success results (+68% sim, +37% real, +28% per-chunk) cannot be checked. The CBF baseline is not in the code. Multi-waypoint chunks need the commercial ruckig pro: the image adds a stub header and switches to the open-source Ruckig constructor, and the Ruckig cloud API was not used.
