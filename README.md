# ur5e-policy-deploy

[![chunk_core CI](https://github.com/sree2334/ur5e-policy-deploy/actions/workflows/chunk_core.yml/badge.svg)](https://github.com/sree2334/ur5e-policy-deploy/actions/workflows/chunk_core.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![MuJoCo](https://img.shields.io/badge/sim-MuJoCo-orange)
[![License: Apache 2.0](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

**Running a VLA policy on a robot arm is a real-time systems problem.** Policies like SmolVLA
and ACT output a chunk of 50 to 100 future joint targets every 50 to 400 ms; the arm needs a
new command every 1 ms. This repo is a real-time-safe ros2_control controller for a UR5e that
closes that gap: inference in its own thread, a wait-free chunk handoff, latency-aware chunk
execution, and smooth 1 kHz upsampling with velocity and acceleration limits. A MuJoCo
benchmark measures how inference latency and execution strategy change task success.
All results are sim-to-sim and labelled as such.

> **Status:** `chunk_core` library done, with 23 tests and CI (ASan/UBSan, TSan, no-allocation
> check). The ros2_control plugin, MuJoCo simulation and benchmark come next.

<!-- 30-60 s video or GIF here once the policy runs in sim. -->

## Results
| Metric | Value |
|---|---|
| Control tick cost p50 / p99 (temporal ensemble, 100-step chunks) | 0.53 / 0.67 µs (cloud container, non-RT kernel) |
| Control loop jitter p99 at 1 kHz | TODO |
| Success vs injected latency, per strategy and policy | TODO |
| Baseline: upstream JointTrajectoryController with blending | TODO |

## Architecture
```
 camera + joint state ──► inference node (Python, 10-50 Hz) ──► ActionChunk{t0_obs, 100 × q}
                                                                      │  wait-free triple buffer
                                                                      ▼
 UR5e (MuJoCo, 1 kHz) ◄── limits ◄── interpolation ◄── executor (switch / latency-skip /
                                      (Catmull-Rom)      cross-fade / temporal ensemble)
                         └──────────── chunk_controller (ros2_control, real-time thread) ──┘
```

## Layout
- `chunk_core/`: C++17, no ROS. Wait-free triple buffer, interpolation (hold, linear,
  Catmull-Rom), executor with four strategies (switch on arrival, latency skip, cross-fade,
  ACT temporal ensembling) and velocity/acceleration limits. Tests include ThreadSanitizer,
  ASan/UBSan and a no-allocation check on the control path.
- `ros2_ws/src/`: chunk_controller (ros2_control plugin), bringup, inference node. *(next)*
- `sim/`: mujoco_ros2_control with the MuJoCo Menagerie UR5e at 1 kHz, actuator delay,
  sensor noise, randomized dynamics. *(next)*
- `bench/`: latency × strategy × policy sweeps. *(later)*
- `docs/walkthrough/`: design walkthroughs, one per part.

## Build and test chunk_core
Needs CMake ≥ 3.16, a C++17 compiler and GoogleTest (`sudo apt install libgtest-dev` on Ubuntu).
```bash
cmake -S chunk_core -B build && cmake --build build -j && ctest --test-dir build --output-on-failure
./build/bench_update   # tick-cost benchmark
```
With sanitizers: add `-DCHUNK_CORE_SANITIZER=address` or `-DCHUNK_CORE_SANITIZER=thread`.

## Design notes
- Why a triple buffer and not a mutex or a queue, the memory orders, and why each strategy
  exists: [docs/walkthrough/01-chunk-core.md](docs/walkthrough/01-chunk-core.md).
- Related upstream work: the ros2_control GSoC 2026 project added trajectory blending to
  JointTrajectoryController. This repo uses it as the baseline.

## What failed
<!-- e.g. the mid-blend switch jump and the acceleration-limit overshoot, once fixed. -->

## License
Apache 2.0, the same as ros2_control.
