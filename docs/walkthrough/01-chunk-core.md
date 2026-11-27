# Walkthrough 1: chunk_core

Goal: after this you can explain every line of `chunk_core/` in an interview, and you have
changed it yourself in at least three places. Budget: one week at 8 to 10 hours.

## The problem in one paragraph

A VLA like SmolVLA or ACT produces a *chunk*: 50 to 100 future joint positions at 10 to 50 Hz.
Inference takes 50 to 400 ms. The arm needs a new position command every 1 ms. So three
things have to happen: (1) hand chunks from a slow, non-real-time thread to a fast, real-time
one without ever blocking the fast one; (2) decide what to do when a new chunk arrives while
the old one is still running, given that the new one was planned for an observation that is
already `latency` old; (3) turn 30 Hz knots into a smooth 1 kHz signal the motors can follow.
`triple_buffer.hpp` is (1), `executor.*` is (2), `interpolation.*` is (3).

## Reading order

### 1. `types.hpp` (10 min)
- `ActionChunk` is a fixed-size struct, about 6.5 KB. No `std::vector`. Why: copying it is a
  bounded `memcpy`, it never allocates, and it can live in a lock-free buffer.
- `static_assert(std::is_trivially_copyable_v<ActionChunk>)` makes the compiler enforce that.
  Add a `std::string` field and see the build fail.
- `t0_ns` is the **observation** time, not the arrival time. Everything latency-related hinges
  on this one field.

### 2. `triple_buffer.hpp` (2 h, the part interviewers will push on)
- Why not a mutex: the RT thread could block while the inference thread holds the lock, and
  if the inference thread is low priority you get priority inversion.
- Why not a queue: only the newest chunk matters, so a queue just stores garbage.
- Three slots: producer owns `back_`, consumer owns `front_`, `middle_` is the one they swap.
  Each side does exactly one atomic `exchange`, never a loop. That makes it **wait-free**,
  which is stronger than lock-free: a lock-free CAS loop can in principle retry forever.
- The fresh bit (`kFresh`) packed into `middle_` tells the consumer whether anything new is
  there, so `update()` is a single relaxed load in the common case.
- Memory orders: the producer's `exchange` is a *release* (your writes into the slot become
  visible to whoever *acquires* the index) and an *acquire* (you may receive the slot the
  consumer just gave back, so its reads must be finished before you write). Hence `acq_rel`
  on both sides. Why the relaxed load in `update()` is fine: it only decides whether to do
  the exchange, and the exchange itself does the acquire.
- `alignas(64)`: the producer and consumer indices sit on different cache lines, so the two
  cores don't keep stealing the same line from each other (false sharing).
- Test to read: `ConcurrentProducerConsumerNeverTears`. It runs in CI under
  ThreadSanitizer, which would flag a data race even if the test happened to pass.

### 3. `interpolation.*` (1 h)
- Zero-order hold, linear, Catmull-Rom. Hold is what you get by "just sending the latest
  action". Linear has velocity jumps at every knot (the test measures 30 to 50 rad/s).
  Catmull-Rom is a cubic through the knots with tangent `(p[i+1] - p[i-1]) / 2`, so velocity is
  continuous (C1).
- The GSoC 2026 work upstream uses a C2 natural cubic spline that solves a tridiagonal system
  over the whole trajectory. Catmull-Rom is local (each segment only needs 4 knots), which is
  why it is cheap enough to evaluate every tick. That trade-off is a good interview answer.

### 4. `executor.*` (3 h)
- `update()` runs every tick: accept a new chunk if one arrived, compute the target, apply
  limits, remember the command.
- The four strategies, and what each assumes:
  - `kSwitchOnArrival` rewrites `t0_ns` to the arrival time. It replays actions planned for
    the past, so the robot lags the plan by the full inference latency.
  - `kLatencySkip` indexes by observation time, so it is on-plan but jumps at each switch
    (`LatencySkipJumpsAtASwitch` proves it).
  - `kCrossFade` blends old into new with smoothstep `3x² - 2x³`, which has zero slope at both
    ends, so the blend itself adds no velocity step.
  - `kTemporalEnsemble` is ACT's method: weights `exp(-m·i)` with `i = 0` the oldest. Note that
    ACT deliberately favours older predictions, which is counter-intuitive and a good question.
- `apply_limits()` clamps velocity, then acceleration, per joint, against the last command.
  It has no look-ahead, so a large step under an acceleration limit can overshoot. See
  exercise 3.
- History is a fixed ring of 16 chunks, so ensembling is O(16 × joints) per tick, bounded.

### 5. `test_realtime.cpp` (30 min)
- Replaces the global `operator new` with a counter. While armed, 5,000 ticks per strategy
  must allocate nothing.
- I checked that it really catches allocations by inserting one into `update()`: it reported
  5,000. My first attempt, `delete new int(1)`, was **not** caught, because since C++14 the
  compiler may remove a new/delete pair. Worth knowing.

## Numbers so far (cloud container, not a real-time kernel)

From `bench_update`, 200,000 ticks with 100-step chunks:

| Strategy | p50 | p99 | max |
|---|---|---|---|
| switch on arrival | 0.08 µs | 0.21 µs | 52 µs |
| latency skip | 0.08 µs | 0.20 µs | 31 µs |
| cross-fade | 0.11 µs | 0.20 µs | 59 µs |
| temporal ensemble | 0.53 µs | 0.67 µs | 65 µs |

The tick costs well under 1 % of a 1 ms budget. The max is dominated by the OS (preemption,
no `mlockall`, no isolated core), not the code. Measuring that properly on your machine with
`chrt -f 80` and a PREEMPT_RT kernel is a later step.

## Exercises (yours)

Write the test first, watch it fail, then fix.

1. **Switch during a blend jumps.** If a third chunk arrives while a cross-fade is still
   running, `previous_` becomes the chunk being faded *in*, so the command jumps by
   `(1 - w)` times the gap. Write a test with chunks at 0, 300 and 350 ms (blend 100 ms) that
   asserts the per-tick step stays small, then fix it. I measured a 0.515 rad step in one
   1 ms tick with that exact scenario. Hint: blend from the last command, or
   keep the blend weight's state.
2. **Ring wrap-around.** No test sends more than 16 chunks to the ensemble. Write one that sends
   40 and checks that only chunks that still cover `now` contribute.
3. **Overshoot under the acceleration limit.** Write a test that commands a 1 rad step with
   `max_acceleration = 10` and checks the command never exceeds 1 rad. It will fail: I
   measured a peak of 1.99 rad, nearly double the target. Decide
   whether to fix it (decelerate when the stopping distance `v² / 2a` reaches the remaining
   distance) or document it, and write down why.
4. **Stale-chunk rejection.** Add `max_latency_ns` to the config: reject chunks older than that
   and count them in the stats.

## Questions to be able to answer without notes
- What is the difference between lock-free and wait-free? Which is the triple buffer?
- What could go wrong if `publish()` used `memory_order_relaxed`?
- Why must nothing in `update()` allocate, lock or throw? Name three hidden ways C++ code
  allocates (e.g. `std::function` captures, `std::vector::push_back`, exceptions).
- Why does the policy timestamp matter more than the arrival time?
- Why does ACT weight older chunks more?
