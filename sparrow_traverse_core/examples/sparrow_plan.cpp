// sparrow_plan - command-line front end to the route planner. The laptop app's local server runs this; it is also
// handy for scripting. No ROS. Reads a request as text lines on stdin, writes ONE JSON object to stdout.
//
//   sparrow_plan --make-demo-grid out.spgrid [cells=96] [cell_m=5] [seed=7]     write a synthetic terrain and exit
//   sparrow_plan --grid terrain.spgrid < request.txt                             plan
//
// request lines (order free, '#' comments allowed):
//   mode fastest|safest        sunlight 0|1        sunoffset <slots>       battery <Wh>      (battery optional)
//   start <x> <y>              wp <x> <y>          (repeat, in visiting order)
//   keepout <x0> <y0> <x1> <y1>      (repeat; map-frame metres)
//   climb <deg> <cross_deg>    overrides the slope limits of the chosen mode (the 25 vs 30 deg question stays a parameter)
// This tool only PLANS. It cannot move or stop a rover.
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include "sparrow_traverse/grid_file.hpp"
#include "sparrow_traverse/route_planner.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

using namespace sparrow;

static int fail(const std::string& why) {
  std::printf("{\"schema\":\"sparrow-route-1\",\"ok\":false,\"fatal\":%s}\n", jsonw::str(why).c_str());
  return 2;
}

int main(int argc, char** argv) {
  std::string gridPath;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--make-demo-grid") && i + 1 < argc) {
      TerrainParams p;
      p.w = p.h = i + 2 < argc ? std::atoi(argv[i + 2]) : 96;
      p.cell = i + 3 < argc ? std::atof(argv[i + 3]) : 5.0;
      p.seed = i + 4 < argc ? std::uint64_t(std::atoll(argv[i + 4])) : 7;
      p.noise_amp_m = 6.0; p.ridge = true; p.n_craters = 4;
      std::string err;
      if (!writeGridFile(argv[i + 1], generateTerrain(p), &err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 1; }
      std::printf("wrote %s (%dx%d, %.1f m cells, seed %llu)\n", argv[i + 1], p.w, p.h, p.cell, (unsigned long long)p.seed);
      return 0;
    }
    if (!std::strcmp(argv[i], "--grid") && i + 1 < argc) gridPath = argv[++i];
  }
  if (gridPath.empty()) return fail("usage: sparrow_plan --grid file.spgrid < request");
  HeightGrid g;
  std::string err;
  if (!readGridFile(gridPath, g, &err)) return fail("cannot read grid: " + err);

  PlannerSettings set;
  set.fastest.battery.enabled = true;  // battery floor is a hard constraint in the app
  set.safest.battery.enabled = true;
  RouteRequest q;
  std::vector<std::array<double, 4>> keep;
  double climb = -1, cross = -1;
  int sunoffset = 0;
  bool haveStart = false;
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ls(line);
    std::string k;
    ls >> k;
    if (k == "mode") { std::string m; ls >> m; if (m == "safest") q.mode = Mode::Safest; else if (m == "fastest") q.mode = Mode::Fastest; else return fail("bad mode: " + m); }
    else if (k == "sunlight") { int v = 0; ls >> v; q.sunlight_only = v != 0; }
    else if (k == "sunoffset") ls >> sunoffset;
    else if (k == "battery") ls >> q.battery_wh;
    else if (k == "start") { ls >> q.start.x >> q.start.y; haveStart = !ls.fail(); }
    else if (k == "wp") { Vec2 w; ls >> w.x >> w.y; if (ls.fail()) return fail("bad wp line"); q.waypoints.push_back(w); }
    else if (k == "keepout") { std::array<double, 4> r; ls >> r[0] >> r[1] >> r[2] >> r[3]; if (ls.fail()) return fail("bad keepout line"); keep.push_back(r); }
    else if (k == "climb") ls >> climb >> cross;
    else return fail("unknown request line: " + k);
  }
  if (!haveStart) return fail("missing start");
  if (q.waypoints.empty()) return fail("no waypoints");
  if (climb > 0 && cross > 0) {
    TraverseConfig& c = (q.mode == Mode::Safest) ? set.safest : set.fastest;
    c.slope.climb_deg = climb; c.slope.cross_deg = cross;
  }
  set.sun_slot_offset = sunoffset;
  TraversePlanner tp(std::move(g), set);
  tp.setBatteryEps(0.05);  // dominance tolerance keeps battery-aware search fast (see bench/RESULTS.md)
  for (const auto& r : keep) tp.addKeepoutRect(r[0], r[1], r[2], r[3]);
  RoutePlanner rp(tp);
  const RouteResult R = rp.plan(q);
  std::printf("%s\n", toJson(R, q.mode, q.sunlight_only).c_str());
  return 0;
}
