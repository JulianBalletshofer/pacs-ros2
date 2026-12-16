// Path-consistency check of the PACS safety filter (sara-shield-pacs), CPU only.
//
// A Panda arm follows a joint-space reference path (the "action chunk" that a
// diffusion policy would output; here a fixed synthetic goal). A dummy human
// hand enters the workspace for a few seconds and leaves again.
// The scenario is run three times with the real SafetyShield class:
//   nominal : human never close (reference path, no braking)
//   pacs    : path-consistent shield (default; paper's method)
//   non_pc  : setNonPathConsistent() (re-planning failsafe, the baseline)
// For each run it reports whether the goal is reached, how many cycles were
// verified unsafe, the time to goal, and the maximal joint-space deviation of
// the executed configurations from the nominal path.
//
// Usage: pacs_path_consistency_demo <config_dir> [output_csv_dir]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "safety_shield/safety_shield.h"

namespace {

struct RunResult {
  std::vector<std::vector<double>> q;
  std::vector<double> speed;
  std::vector<int> safe;
  int unsafe_cycles = 0;
  bool reached = false;
  double t_goal = -1.0;
};

const std::vector<double> kInitQ = {0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0};
const std::vector<double> kGoalQ = {0.9, 0.5, -0.4, -1.0, 0.4, 1.9, 0.6};
constexpr double kDt = 0.002;
constexpr double kTMax = 30.0;
constexpr double kHumanIn = 1.0;
constexpr double kHumanOut = 4.0;

std::vector<reach_lib::Point> humanPoints(bool close) {
  // 9 joints of human_reach_TUM_lab.yaml; only the left hand (index 2) is
  // tracked, all other joints are far away (same convention as the upstream
  // dummy human_motion_tracker).
  std::vector<reach_lib::Point> pts(9, reach_lib::Point(0.0, -10.0, 0.0));
  if (close) {
    pts[2] = reach_lib::Point(0.75, 0.35, 0.45);
  } else {
    pts[2] = reach_lib::Point(0.0, -10.0, 0.0);
  }
  return pts;
}

double dist(const std::vector<double>& a, const std::vector<double>& b) {
  double s = 0.0;
  for (size_t i = 0; i < a.size(); ++i) s += (a[i] - b[i]) * (a[i] - b[i]);
  return std::sqrt(s);
}

// distance of point p to segment [a, b] in joint space
double segDist(const std::vector<double>& p, const std::vector<double>& a, const std::vector<double>& b) {
  double ab2 = 0.0, apab = 0.0;
  for (size_t i = 0; i < p.size(); ++i) {
    ab2 += (b[i] - a[i]) * (b[i] - a[i]);
    apab += (p[i] - a[i]) * (b[i] - a[i]);
  }
  double u = ab2 > 1e-18 ? std::clamp(apab / ab2, 0.0, 1.0) : 0.0;
  double s = 0.0;
  for (size_t i = 0; i < p.size(); ++i) {
    double c = a[i] + u * (b[i] - a[i]);
    s += (p[i] - c) * (p[i] - c);
  }
  return std::sqrt(s);
}

double pathDeviation(const std::vector<std::vector<double>>& path, const std::vector<std::vector<double>>& ref) {
  double max_dev = 0.0;
  for (const auto& p : path) {
    double best = 1e9;
    for (size_t k = 0; k + 1 < ref.size(); ++k) best = std::min(best, segDist(p, ref[k], ref[k + 1]));
    max_dev = std::max(max_dev, best);
  }
  return max_dev;
}

RunResult runScenario(const std::string& cfg, bool with_human, bool path_consistent) {
  reach_lib::AABB table({-1.0, -1.0, -0.1}, {1.0, 1.0, 0.0});
  std::vector<reach_lib::AABB> env = {table};
  auto shield_type = safety_shield::ShieldType::SSM;
  safety_shield::SafetyShield shield(kDt, cfg + "/trajectory_parameters_panda.yaml",
                                     cfg + "/robot_parameters_panda.yaml", cfg + "/human_reach_TUM_lab.yaml", 0.0, 0.0,
                                     0.0, 0.0, 0.0, 0.0, kInitQ, env, shield_type);
  if (!path_consistent) {
    shield.setNonPathConsistent();
    shield.reset(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, kInitQ, 0.0, env, shield_type);
  }
  RunResult r;
  double t = 0.0;
  bool goal_sent = false;
  const int steps = static_cast<int>(kTMax / kDt);
  for (int i = 0; i < steps; ++i) {
    t += kDt;
    bool close = with_human && t >= kHumanIn && t < kHumanOut;
    shield.humanMeasurement(humanPoints(close), t);
    if (!goal_sent) {
      std::vector<double> zero(kGoalQ.size(), 0.0);
      shield.newLongTermTrajectory(kGoalQ, zero);
      goal_sent = true;
    }
    safety_shield::Motion m = shield.step(t);
    bool safe = shield.getSafety();
    r.q.push_back(m.getAngle());
    double v = 0.0;
    for (double vi : m.getVelocity()) v += vi * vi;
    r.speed.push_back(std::sqrt(v));
    r.safe.push_back(safe ? 1 : 0);
    if (!safe) r.unsafe_cycles++;
    if (!r.reached && dist(m.getAngle(), kGoalQ) < 1e-3 && r.speed.back() < 1e-3) {
      r.reached = true;
      r.t_goal = t;
    }
    if (r.reached && t > r.t_goal + 0.5) break;
  }
  return r;
}

void writeCsv(const std::string& file, const RunResult& r) {
  std::ofstream f(file);
  f << "t,speed,safe";
  for (size_t j = 0; j < kInitQ.size(); ++j) f << ",q" << j + 1;
  f << "\n";
  for (size_t i = 0; i < r.q.size(); ++i) {
    f << (i + 1) * kDt << "," << r.speed[i] << "," << r.safe[i];
    for (double qj : r.q[i]) f << "," << qj;
    f << "\n";
  }
}

double minSpeedWhileHuman(const RunResult& r) {
  double vmin = 1e9;
  for (size_t i = 0; i < r.speed.size(); ++i) {
    double t = (i + 1) * kDt;
    if (t >= kHumanIn + 0.5 && t < kHumanOut) vmin = std::min(vmin, r.speed[i]);
  }
  return vmin;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <config_dir> [output_csv_dir]\n", argv[0]);
    return 2;
  }
  spdlog::set_level(spdlog::level::warn);
  const std::string cfg = argv[1];
  RunResult nominal = runScenario(cfg, false, true);
  RunResult pacs = runScenario(cfg, true, true);
  RunResult nonpc = runScenario(cfg, true, false);
  if (argc > 2) {
    const std::string out = argv[2];
    writeCsv(out + "/nominal.csv", nominal);
    writeCsv(out + "/pacs.csv", pacs);
    writeCsv(out + "/non_pc.csv", nonpc);
  }
  double dev_pacs = pathDeviation(pacs.q, nominal.q);
  double dev_nonpc = pathDeviation(nonpc.q, nominal.q);
  auto report = [](const char* name, const RunResult& r, double dev, double vmin) {
    std::printf("[pacs] %-8s reached_goal=%d t_goal=%.3f s unsafe_cycles=%d min_speed_with_human=%.4f rad/s "
                "max_dev_from_nominal_path=%.6f rad\n",
                name, r.reached ? 1 : 0, r.t_goal, r.unsafe_cycles, vmin, dev);
  };
  report("nominal", nominal, 0.0, minSpeedWhileHuman(nominal));
  report("pacs", pacs, dev_pacs, minSpeedWhileHuman(pacs));
  report("non_pc", nonpc, dev_nonpc, minSpeedWhileHuman(nonpc));

  bool ok = nominal.reached && nominal.unsafe_cycles == 0 && pacs.reached && pacs.unsafe_cycles > 0 &&
            pacs.t_goal > nominal.t_goal && dev_pacs < 1e-3;
  std::printf("[pacs] CHECK nominal reaches goal without intervention, PACS brakes for the human (%d unsafe cycles, "
              "%.2f s slower) and stays on the nominal path (dev %.2e rad; non-path-consistent baseline dev %.2e rad): %s\n",
              pacs.unsafe_cycles, pacs.t_goal - nominal.t_goal, dev_pacs, dev_nonpc, ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
