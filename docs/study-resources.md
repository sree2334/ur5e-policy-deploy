# Study resources, by part of the project

Ordered by how directly they help. Free unless marked.

## Modern C++ basics
- [learncpp.com](https://www.learncpp.com): the best free course. Skim to fill gaps, especially
  move semantics, `constexpr`, templates, RAII.
- CppCon "Back to Basics" track on YouTube (search the CppCon channel): short talks on single
  topics such as move semantics, templates and smart pointers.
- *A Tour of C++*, 3rd edition, Bjarne Stroustrup (book, paid): about 250 pages on modern C++.

## Atomics, lock-free and wait-free
- [Preshing on Programming](https://preshing.com): read the posts on acquire and release
  semantics and on lock-free programming. Best free explanation of memory ordering.
- Herb Sutter, "atomic<> Weapons" (C++ and Beyond 2012, on YouTube): the classic two-part
  talk on the memory model.
- Fedor Pikus, "C++ atomics, from basic to advanced" (CppCon 2017, on YouTube).
- *C++ Concurrency in Action*, 2nd edition, Anthony Williams (book, paid): chapters 5 and 7 cover
  the memory model and lock-free structures.

## Real-time programming
- Ross Bencina, "Real-time audio programming 101: time waits for nothing" (rossbencina.com):
  the rules for a real-time loop. Audio has the same constraints as a 1 kHz controller.
- Timur Doumler's CppCon talks on real-time programming in C++ (on YouTube).
- [ROS 2 Real-Time Working Group](https://ros-realtime.github.io): PREEMPT_RT setup, `chrt`,
  memory locking, measuring latency.

## ros2_control
- [ros2_control docs](https://control.ros.org): read the "Getting started" section and the
  architecture page, then the guide to writing a new controller.
- [ros2_control_demos](https://github.com/ros-controls/ros2_control_demos): run examples 1
  and 2 before reading our controller.
- [GSoC 2026 Physical AI page](https://control.ros.org/master/doc/resources/gsoc2026_physical_ai.html):
  the upstream work we compare against.
- [mujoco_ros2_control](https://control.ros.org/jazzy/doc/mujoco_ros2_control/doc/index.html).

## Action chunking (you know most of this already)
- ACT: Zhao et al., [Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware](https://arxiv.org/abs/2304.13705), section on temporal ensembling.
- Real-time chunking: Black et al., [Real-Time Execution of Action Chunking Flow Policies](https://arxiv.org/abs/2506.07339). Read this before the benchmark week: it is the closest prior work to what we measure.
- SmolVLA: [arXiv 2506.01844](https://arxiv.org/abs/2506.01844), the section on asynchronous inference.
