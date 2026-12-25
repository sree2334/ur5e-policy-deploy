<div align="center">

# Real-Time UR5e Control for Moving-Line Tasks

**Real-time execution of VLA action chunks on a UR5e, in C++ and ros2_control**

[![chunk_core CI](https://github.com/sree2334/ur5e-moving-line-control/actions/workflows/chunk_core.yml/badge.svg)](https://github.com/sree2334/ur5e-moving-line-control/actions/workflows/chunk_core.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![MuJoCo](https://img.shields.io/badge/sim-MuJoCo-orange)
[![License: Apache 2.0](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

</div>

On a moving line, a robot arm has to be in the right place at the right moment, even when the AI
model that guides it answers late. This project keeps a UR5e on time in simulation.

Policies like SmolVLA and ACT output a chunk of 50 to 100 future joint targets every 50 to
400 ms. The arm needs a new command every 1 ms, and by the time a chunk arrives the observation
it was planned from is already old. This repo closes that gap: inference in its own thread, a
wait-free chunk handoff, latency-aware execution strategies, and smooth 1 kHz upsampling with
velocity and acceleration limits. A closed-loop MuJoCo benchmark measures how latency and
strategy change task success. All results are sim-to-sim and labelled as such.

<p align="center">
  <img src="docs/img/strategies.png" alt="Joint command over time for four chunk execution strategies against the true trajectory" width="860">
</p>

<sub>Output of [`strategy_demo`](chunk_core/examples/strategy_demo.cpp): one synthetic chunk
stream (50-step chunks every 300 ms, 150 ms inference latency, ±0.06 rad disagreement between
chunks) run through each strategy. Regenerate with `scripts/plot_strategies.py`.</sub>

## Status

| Part | State |
|---|---|
| `chunk_core`: buffer, executor, interpolation (C++17, no ROS) | ✅ Done, 25 tests, CI with ASan/UBSan and TSan |
| `chunk_controller`: ros2_control plugin at 1 kHz | ✅ Done, end-to-end test with controller_manager and mock hardware, CI on ROS 2 Jazzy |
| MuJoCo UR5e closed-loop benchmark: latency × strategy, randomized arm | ✅ Done, synthetic policy |
| Same benchmark with trained policies (ACT, SmolVLA) | ⏳ Later |

## Results so far

**Strategy comparison** on the synthetic stream above, measured after the first second:

| Strategy | RMS error vs true trajectory | Largest step between ticks |
|---|---|---|
| Switch on arrival (what a naive deployment does) | 148.1 mrad | 65.1 mrad |
| Latency skip | 32.2 mrad | 65.5 mrad |
| Cross-fade (100 ms) | 31.8 mrad | **2.1 mrad** |
| Temporal ensemble (ACT, m = 0.01) | **17.2 mrad** | 11.8 mrad |

Using the observation timestamp cuts the error by about 4.6×. Cross-fading removes the jumps
at each new chunk. Temporal ensembling averages away the disagreement between chunks, but
still steps a little whenever a chunk joins or leaves the average. Limits are off here so that
the strategies themselves are visible.

**Control tick cost:** 0.53 µs p50, 0.67 µs p99 (temporal ensemble, 100-step chunks, cloud
container, non-RT kernel). Loop jitter and task success come with the sim.

## Closed-loop benchmark in MuJoCo

<p align="center">
  <img src="docs/img/latency_benchmark.png" alt="Task success and hold error against inference latency for four strategies" width="860">
</p>

A UR5e from MuJoCo Menagerie runs at 1 kHz with `chunk_core` in the loop. The task is a timed
reach: the gripper has to be within 1 cm of each of four targets for at least 100 ms of that
target's 400 ms hold window, as in a grasp on a moving line. 20 seeds per cell; each seed
randomizes actuator gains (±20%), joint damping (0.5 to 2×) and gravity compensation (90 to 100%).

| Latency | Switch on arrival | Latency skip | Cross-fade | Temporal ensemble |
|---|---|---|---|---|
| 0 ms | 90% | 90% | 95% | **100%** |
| 50 ms | 75% | 95% | 95% | **100%** |
| 100 ms | 50% | 100% | 100% | **100%** |
| 150 ms | 0% | 100% | 100% | **100%** |
| 400 ms | 0% | 95% | 100% | **100%** |

- **Executing a chunk from its first step fails once inference takes 150 ms**, because the arm
  then runs a plan that is already 150 ms old. Skipping the stale steps fixes that.
- **Temporal ensembling keeps the gripper about 2.5× closer to the target** during holds
  (2.4 mm against 6 mm), because it averages out the error each new chunk brings.
- **Cross-fading produces commands the arm can follow as they are:** the velocity and
  acceleration limiter acts on about 1% of ticks, against about 25% for the other strategies,
  which jump a little at every chunk boundary.

The policy is synthetic so that latency can be swept on its own: every 200 ms it plans from the
observed joint state along the reference motion, and each chunk carries a random offset
(σ = 6 mrad per joint). Limits are π rad/s and 15 rad/s² per joint. Menagerie's position servos
lag a real UR5e by about 200 ms, so their stiffness is raised 10×. Full data in
[`results/ur5e_bench.csv`](results/ur5e_bench.csv).

**Bug the benchmark found:** the first version of the acceleration limit had no braking term, so
on a step at a chunk boundary it approached at full speed, overshot and rang (hold errors above
10 cm). The limiter now tracks the target's own velocity and closes any gap along a discrete
braking curve; two new tests cover the step and the moving target.

## How it works

```mermaid
flowchart LR
    obs["Camera + joint state"] --> inf["Inference node<br/>Python, 10-50 Hz"]
    inf -- "ActionChunk<br/>(obs time, 50-100 targets)" --> buf[["Wait-free<br/>triple buffer"]]
    subgraph rt["chunk_controller: real-time thread, 1 kHz"]
        buf --> ex["Executor<br/>4 strategies"] --> interp["Catmull-Rom<br/>upsampling"] --> lim["Velocity and<br/>acceleration limits"]
    end
    lim --> arm["UR5e<br/>(MuJoCo)"]
```

- **Triple buffer, not a mutex or a queue.** The control thread must never block, and only
  the newest chunk matters. Each side does a single atomic exchange, so it is wait-free.
- **Timestamps on observations, not arrivals.** Each chunk carries the time of the
  observation it was planned from, so the executor knows how stale it is.
- **No allocation on the control path.** A test replaces `operator new` and fails if
  `update()` ever allocates.

The design trade-offs are in [docs/walkthrough/01-chunk-core.md](docs/walkthrough/01-chunk-core.md).

## Quick start

```bash
sudo apt install cmake g++ libgtest-dev
cmake -S chunk_core -B build && cmake --build build -j
ctest --test-dir build --output-on-failure   # 25 tests
./build/bench_update                         # tick cost per strategy
./build/strategy_demo > demo.csv && python3 scripts/plot_strategies.py demo.csv strategies.png
```

For sanitizer builds, add `-DCHUNK_CORE_SANITIZER=address` or `-DCHUNK_CORE_SANITIZER=thread`.

ROS 2 Jazzy controller:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -y
cd ros2_ws && colcon build && colcon test && colcon test-result --verbose
```

The controller subscribes to `~/chunk` (`trajectory_msgs/JointTrajectory`). The header stamp is
the time of the observation the chunk was planned from, and the points are evenly spaced. An
example UR5e configuration is in
[`ros2_ws/src/chunk_controller/config`](ros2_ws/src/chunk_controller/config/ur5e_chunk_controller.yaml).

MuJoCo benchmark (about 20 s on two cores):

```bash
pip install mujoco matplotlib
./scripts/fetch_ur5e.sh
cmake -S sim -B build-sim -DMUJOCO_DIR=$(python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
cmake --build build-sim -j
./build-sim/ur5e_bench sim/models/universal_robots_ur5e/scene.xml 20 > results/ur5e_bench.csv
python3 scripts/plot_benchmark.py results/ur5e_bench.csv latency_benchmark.png
```

## Repository layout

```
chunk_core/      C++17 library: triple buffer, executor, interpolation, tests, benchmarks
ros2_ws/src/     chunk_controller: ros2_control plugin, example UR5e config
sim/             closed-loop MuJoCo benchmark with the Menagerie UR5e
results/         benchmark data
docs/            design walkthroughs and figures
```

## Related work

The ros2_control GSoC 2026 project added trajectory blending to JointTrajectoryController.
The benchmark will use it as the baseline.

## License

Apache 2.0, the same as ros2_control.
