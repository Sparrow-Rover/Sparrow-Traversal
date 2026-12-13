// benchmark.cpp - planning time and expanded nodes for the SPARROW traverse core.
//
// Scenarios: static | static+battery | sunlight | sunlight+battery, on 96x96 and 256x256 grids.
// Every number printed is MEASURED on the machine running this binary. Laptop timing does NOT predict the
// Jetson Orin Nano Super; do not extrapolate. Record Orin results in bench/RESULTS.md (marked section).
//
// Usage: sparrow_bench [pairs_per_case=8] [max_expansions=2000000]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "sparrow_traverse/dem_environment.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

using namespace sparrow;
using Clock = std::chrono::steady_clock;

namespace {
struct Pair { int sx, sy, gx, gy; };

double median(std::vector<double> v) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

struct CaseResult {
  int found = 0, noroute = 0, capped = 0;  // capped = expansion or node limit hit
  std::vector<double> ms_found, expanded_found, ms_all;
  std::size_t max_nodes_used = 0, max_node_bytes = 0;
  std::size_t expanded_all = 0;
};

void runCase(const char* label, int n, bool sun, bool battery, int pairsN, std::size_t maxExp, double batteryEps) {
  TerrainParams tp;  // ridge-free gentle terrain: the 60 m test ridge would shadow most of the map at low sun
  tp.w = tp.h = n;
  tp.cell = 5.0;
  tp.seed = 29;
  tp.noise_amp_m = 6.0;
  tp.ridge = false;
  tp.n_craters = std::max(4, n / 24);
  HeightGrid g = generateTerrain(tp);

  TraverseConfig cfg = TraverseConfig::safest();
  cfg.sun.enabled = sun;
  cfg.sun.elevation_deg = 5.0;
  cfg.battery.enabled = battery;

  double sunMs = 0;
  std::size_t sunBytes = 0;
  SunlightSchedule* sched = nullptr;
  if (sun) {
    auto t = Clock::now();
    sched = new SunlightSchedule(g, cfg.sun);
    sunMs = ms_since(t);
    sunBytes = sched->bytes();
  }
  PlaceholderBatteryModel model;
  DemEnvironment env(g, cfg, {}, sched, battery ? &model : nullptr);

  const std::size_t maxNodes = (n >= 256) ? (1u << 22) : (1u << 21);
  SearchWorkspace ws(maxNodes);
  SearchOptions opt;
  opt.max_expansions = maxExp;
  opt.battery_eps = batteryEps;

  Rng r(2024);
  std::vector<Pair> pairs;
  while (int(pairs.size()) < pairsN) {
    Pair p{r.range(0, n - 1), r.range(0, n - 1), r.range(0, n - 1), r.range(0, n - 1)};
    if (std::hypot(p.sx - p.gx, p.sy - p.gy) < 0.5 * n) continue;
    pairs.push_back(p);
  }
  CaseResult cr;
  for (const Pair& p : pairs) {
    auto res = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws, opt);
    cr.ms_all.push_back(res.planning_ms);
    cr.expanded_all += res.expanded;
    cr.max_nodes_used = std::max(cr.max_nodes_used, res.nodes_used);
    cr.max_node_bytes = std::max(cr.max_node_bytes, res.node_bytes);
    switch (res.status) {
      case SearchStatus::Found:
        ++cr.found;
        cr.ms_found.push_back(res.planning_ms);
        cr.expanded_found.push_back(double(res.expanded));
        break;
      case SearchStatus::NoRoute:
      case SearchStatus::InvalidStart:
      case SearchStatus::InvalidGoal: ++cr.noroute; break;
      default: ++cr.capped; break;
    }
  }
  auto mx = [](const std::vector<double>& v) { return v.empty() ? 0.0 : *std::max_element(v.begin(), v.end()); };
  std::printf("| %-22s | %3dx%-3d | %d/%d/%d | %9.1f | %9.1f | %12.0f | %12zu | %8.1f | %s |\n", label, n, n, cr.found,
              cr.noroute, cr.capped, median(cr.ms_found), mx(cr.ms_found), median(cr.expanded_found), cr.expanded_all,
              double(cr.max_node_bytes) / (1024.0 * 1024.0),
              sun ? (std::string("sun precompute ") + std::to_string(int(sunMs)) + " ms, masks " +
                     std::to_string(sunBytes / 1024) + " KiB").c_str()
                  : "");
  std::fflush(stdout);
  delete sched;
}
}  // namespace

int main(int argc, char** argv) {
  const int pairsN = argc > 1 ? std::atoi(argv[1]) : 8;
  const std::size_t maxExp = argc > 2 ? std::size_t(std::atoll(argv[2])) : 2000000;
  std::printf("# SPARROW traverse core benchmark\n");
  std::printf("# Build: %s, C++%ld.  pairs/case=%d  max_expansions=%zu  (all values MEASURED on this machine)\n",
#ifdef NDEBUG
              "Release",
#else
              "Debug (numbers not representative)",
#endif
              long(__cplusplus), pairsN, maxExp);
  std::printf("# Terrain: synthetic value-noise + craters, cell=5 m, seed 29, Safest mode. Pairs separated by >= n/2 cells.\n");
  std::printf("# found/noroute/capped counts plans; ms and expanded columns are over FOUND plans only (median, max);\n");
  std::printf("# 'expanded total' covers all plans including failures. No-route searches exhaust the space and dominate cost.\n\n");
  std::printf("| scenario               | grid    | f/n/c | ms median | ms max    | expanded med | expanded tot | peak MiB | notes |\n");
  std::printf("|------------------------|---------|-------|-----------|-----------|--------------|--------------|----------|-------|\n");
  for (int n : {96, 256}) {
    runCase("static", n, false, false, pairsN, maxExp, 0.0);
    runCase("static+battery (exact)", n, false, true, pairsN, maxExp, 0.0);
    runCase("static+battery eps=0.05", n, false, true, pairsN, maxExp, 0.05);
    runCase("sunlight", n, true, false, pairsN, maxExp, 0.0);
    runCase("sunlight+battery (exact)", n, true, true, pairsN, maxExp, 0.0);
    runCase("sunlight+battery eps=.05", n, true, true, pairsN, maxExp, 0.05);
  }
  std::printf("\n# ---- ORIN (Jetson Orin Nano Super) RESULTS: NOT YET MEASURED ----\n");
  std::printf("# Run this binary on the Orin in MAXN SUPER mode with `sudo tegrastats --interval 500 --logfile orin.log`\n");
  std::printf("# running alongside, then paste the table and tegrastats peak RAM / CPU%% / GPU%% / power into bench/RESULTS.md.\n");
  return 0;
}
