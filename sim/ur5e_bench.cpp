// Closed-loop benchmark: a UR5e in MuJoCo, commanded at 1 kHz through chunk_core's executor.
//
// Task: a timed reach. The gripper site must be within 1 cm of each of four targets for at
// least 100 ms of that target's 400 ms hold window, like a grasp on a moving line. An episode
// succeeds when all four targets are hit.
//
// Policy: synthetic, so that latency can be swept independently of model quality. Every
// 200 ms the "policy" looks at the arm, and its chunk arrives `latency` later. The chunk is
// the reference motion from the observation time onwards, corrected towards the observed
// joint state, plus an error that is constant within a chunk and redrawn for every chunk
// (consecutive chunks of real policies disagree like this).
//
// Each seed also randomizes the arm: actuator gains, joint damping and imperfect gravity
// compensation. All of this is sim-to-sim; nothing here is a real-robot result.
//
// Usage: ur5e_bench <scene.xml> [seeds] > results.csv
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

#include "chunk_core/executor.hpp"

using namespace chunk_core;

namespace {

constexpr int kJ = 6;
constexpr std::int64_t kMs = 1'000'000;
constexpr double kPi = 3.14159265358979323846;

using Q = std::array<double, kJ>;

// ---- reference motion: hold, then four minimum-jerk moves, each followed by a 400 ms hold ----
const Q kHome = {-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};
const Q kOffsets[5] = {{0, 0, 0, 0, 0, 0},
                       {0.6, 0.3, -0.4, 0.1, 0.0, 0.0},
                       {-0.5, 0.2, -0.3, 0.1, 0.0, 0.5},
                       {0.3, -0.2, 0.3, -0.1, 0.0, -0.5},
                       {0, 0, 0, 0, 0, 0}};
constexpr double kStart = 1.0, kMove = 1.0, kHold = 0.4, kEnd = kStart + 4 * (kMove + kHold) + 0.4;

Q waypoint(int k) {
  Q q;
  for (int j = 0; j < kJ; ++j) q[j] = kHome[j] + kOffsets[k][j];
  return q;
}

Q reference(double t) {
  if (t <= kStart) return waypoint(0);
  for (int k = 1; k <= 4; ++k) {
    const double t0 = kStart + (k - 1) * (kMove + kHold);
    if (t < t0 + kMove) {
      const double s = (t - t0) / kMove, a = s * s * s * (10 - 15 * s + 6 * s * s);
      const Q p = waypoint(k - 1), n = waypoint(k);
      Q q;
      for (int j = 0; j < kJ; ++j) q[j] = p[j] + a * (n[j] - p[j]);
      return q;
    }
    if (t < t0 + kMove + kHold) return waypoint(k);
  }
  return waypoint(4);
}

double hold_start(int k) { return kStart + (k - 1) * (kMove + kHold) + kMove; }  // k = 1..4

// ---- one episode ----
struct Result {
  int goals_hit = 0;
  double rms_ee_mm = 0, max_step_mrad = 0;
  std::uint64_t limited_ticks = 0;
};

Result run_episode(const mjModel* base, Strategy strategy, double latency_s, unsigned seed) {
  mjModel* m = mj_copyModel(nullptr, base);
  mjData* d = mj_makeData(m);
  std::mt19937 rng(seed);  // same seed -> same arm and same chunk errors for every strategy
  std::uniform_real_distribution<double> u(0, 1);
  std::normal_distribution<double> chunk_err(0.0, 0.006);  // rad, per joint, per chunk

  // Menagerie's position servos lag a real UR5e by about 200 ms (damping / stiffness), so the
  // stiffness is raised 10x with the damping kept, then both are randomized per seed.
  for (int a = 0; a < m->nu; ++a) {
    const double g = 0.8 + 0.4 * u(rng);
    m->actuator_gainprm[a * mjNGAIN] *= 10.0 * g;
    m->actuator_biasprm[a * mjNBIAS + 1] *= 10.0 * g;
    m->actuator_biasprm[a * mjNBIAS + 2] *= g;
  }
  for (int j = 0; j < m->nv; ++j) m->dof_damping[j] *= 0.5 + 1.5 * u(rng);
  const double gravcomp = 0.9 + 0.1 * u(rng);
  for (int b = 1; b < m->nbody; ++b) m->body_gravcomp[b] = gravcomp;

  // Targets: gripper site position at each waypoint
  const int site = mj_name2id(m, mjOBJ_SITE, "attachment_site");
  std::array<std::array<double, 3>, 5> goal{};
  for (int k = 0; k <= 4; ++k) {
    const Q w = waypoint(k);
    for (int j = 0; j < kJ; ++j) d->qpos[j] = w[j];
    mj_kinematics(m, d);
    for (int i = 0; i < 3; ++i) goal[k][i] = d->site_xpos[3 * site + i];
  }

  mj_resetData(m, d);
  for (int j = 0; j < kJ; ++j) d->qpos[j] = d->ctrl[j] = kHome[j];
  mj_forward(m, d);

  ExecutorConfig cfg;
  cfg.strategy = strategy;
  cfg.joints = kJ;
  for (int j = 0; j < kJ; ++j) {
    cfg.max_velocity[j] = kPi;  // UR5e joint speed limit
    // No acceleration limit: the executor's limiter has no braking term yet, so it overshoots
    // and rings on the steps at chunk boundaries (see README, open issues).
  }
  ChunkExecutor ex(cfg);
  JointVec q0{};
  for (int j = 0; j < kJ; ++j) q0[j] = kHome[j];
  ex.reset(q0);

  const std::int64_t period = 200 * kMs, latency = static_cast<std::int64_t>(latency_s * 1e9);
  const std::int64_t end = static_cast<std::int64_t>(kEnd * 1e9);
  std::vector<Q> q_log;  // measured joint state, one entry per ms
  q_log.reserve(static_cast<std::size_t>(end / kMs) + 1);

  ActionChunk chunk;
  chunk.joints = kJ;
  chunk.steps = 50;
  chunk.step_ns = 33'333'333;  // 30 Hz, a 1.67 s horizon

  int in_tol_ms[5] = {}, best_run_ms[5] = {};
  double sq = 0, prev_cmd[kJ];
  for (int j = 0; j < kJ; ++j) prev_cmd[j] = kHome[j];
  long n = 0;
  Result r;

  for (std::int64_t t = 0; t <= end; t += kMs) {
    Q q;
    for (int j = 0; j < kJ; ++j) q[j] = d->qpos[j];
    q_log.push_back(q);

    const bool fresh = t >= latency && (t - latency) % period == 0;
    if (fresh) {
      const std::int64_t t_obs = t - latency;
      const Q q_obs = q_log[static_cast<std::size_t>(t_obs / kMs)];
      const Q r_obs = reference(t_obs * 1e-9);
      Q bias;
      for (int j = 0; j < kJ; ++j) bias[j] = chunk_err(rng);
      chunk.seq++;
      chunk.t0_ns = t_obs;
      for (std::size_t i = 0; i < chunk.steps; ++i) {
        const double ti = (t_obs + static_cast<std::int64_t>(i) * chunk.step_ns) * 1e-9;
        const Q ref = reference(ti);
        const double pull = std::exp(-(ti - t_obs * 1e-9) / 0.1);  // closes the loop on q_obs
        for (int j = 0; j < kJ; ++j)
          chunk.actions[i][static_cast<std::size_t>(j)] =
              ref[j] + pull * (q_obs[j] - r_obs[j]) + bias[j];
      }
    }

    const JointVec& cmd = ex.update(t, fresh ? &chunk : nullptr);
    for (int j = 0; j < kJ; ++j) {
      d->ctrl[j] = cmd[static_cast<std::size_t>(j)];
      r.max_step_mrad = std::fmax(r.max_step_mrad, 1e3 * std::fabs(cmd[j] - prev_cmd[j]));
      prev_cmd[j] = cmd[static_cast<std::size_t>(j)];
    }
    mj_step(m, d);

    // Scoring
    const double ts = t * 1e-9;
    for (int k = 1; k <= 4; ++k) {
      if (ts < hold_start(k) || ts >= hold_start(k) + kHold) continue;
      double e2 = 0;
      for (int i = 0; i < 3; ++i) {
        const double e = d->site_xpos[3 * site + i] - goal[k][i];
        e2 += e * e;
      }
      sq += e2;
      ++n;
      in_tol_ms[k] = std::sqrt(e2) < 0.01 ? in_tol_ms[k] + 1 : 0;
      if (in_tol_ms[k] > best_run_ms[k]) best_run_ms[k] = in_tol_ms[k];
    }
  }
  for (int k = 1; k <= 4; ++k) r.goals_hit += best_run_ms[k] >= 100;
  r.rms_ee_mm = 1e3 * std::sqrt(sq / static_cast<double>(n));
  r.limited_ticks = ex.stats().limited_ticks;
  mj_deleteData(d);
  mj_deleteModel(m);
  return r;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <scene.xml> [seeds]\n", argv[0]);
    return 1;
  }
  char err[1000] = "";
  mjModel* m = mj_loadXML(argv[1], nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "could not load model: %s\n", err);
    return 1;
  }
  m->opt.timestep = 0.001;  // one physics step per control tick
  const int seeds = argc > 2 ? std::atoi(argv[2]) : 20;
  const char* names[4] = {"switch_on_arrival", "latency_skip", "cross_fade", "temporal_ensemble"};
  const double latencies[] = {0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4};

  std::printf(
      "latency_ms,strategy,seed,success,goals_hit,rms_hold_error_mm,max_step_mrad,limited_ticks\n");
  for (double lat : latencies)
    for (int s = 0; s < 4; ++s)
      for (int seed = 0; seed < seeds; ++seed) {
        const Result r =
            run_episode(m, static_cast<Strategy>(s), lat, 1000u + static_cast<unsigned>(seed));
        std::printf("%.0f,%s,%d,%d,%d,%.2f,%.2f,%llu\n", lat * 1e3, names[s], seed,
                    r.goals_hit == 4, r.goals_hit, r.rms_ee_mm, r.max_step_mrad,
                    static_cast<unsigned long long>(r.limited_ticks));
      }
  mj_deleteModel(m);
}
