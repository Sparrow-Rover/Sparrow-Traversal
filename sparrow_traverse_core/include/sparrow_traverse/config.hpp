// config.hpp - the single place every tunable number of the traverse planner lives.
//
// EVERY numeric default below is a PLACEHOLDER (marked TBD) unless the project documents fix it.
// Nothing here is a measurement. Requirement traceability is noted per group.
#pragma once
#include <cstddef>

namespace sparrow {

enum class Mode { Fastest, Safest };

// Hard slope limits. Blocked edges, never traded against speed.
// Traces to: MR-233 (climb/descend slope; project still undecided between 25 and 30 deg - see README),
//            MR-231 (tip-over margin; cross-slope limit).
struct SlopeLimits {
  double climb_deg = 25.0;  // along-track limit. TBD - 25 vs 30 deg unresolved in the project.
  double cross_deg = 25.0;  // cross-slope limit. TBD - placeholder (Fastest cross limit was not specified).
};

// Speed vs along-track slope (+ = uphill).  Traces to: MR-241 (speed range), TBD requirement for the curve.
struct SpeedModel {
  double v0 = 3.0;               // m/s, demo-scale nominal speed. TBD - placeholder.
  double slope_ref_deg = 25.0;   // slope at which the curve is normalised. TBD - placeholder.
  double uphill_gain = 0.6;      // uphill: v0*max(min_frac, 1 - gain*s/ref). TBD - placeholder.
  double uphill_min_frac = 0.3;  // TBD - placeholder.
  double downhill_gain = 0.1;    // downhill: v0*(1 + gain*min(1,|s|/ref)). TBD - placeholder.
};

// cost = t * (1 + k q^2),  q = max(|s|, cross, hw*hazard) / q_ref.   Traces to: TBD requirement (safety margin).
struct CostModel {
  double k = 0.0;                 // Fastest 0, Safest 4. TBD - placeholder.
  double hw = 0.7;                // hazard weight (used when k>0 only matters). TBD - placeholder.
  int hazard_radius_cells = 2;    // max-filter radius for hazard. TBD - placeholder.
  double q_ref_deg = 25.0;        // normalising slope for q. TBD - placeholder.
};

// Time-varying hard obstacles (shadows). Traces to: ConOps autonomous-traverse scenario (moving shadows); TBD MR id.
struct SunConfig {
  bool enabled = false;
  int n_sun = 36;                 // number of precomputed sun positions. TBD - placeholder.
  int horizon_slots = 360;        // planning horizon in slots. TBD - placeholder.
  double slot_s = 3.0;            // seconds per slot. TBD - placeholder.
  double elevation_deg = 5.0;     // sun elevation above local horizontal. TBD - placeholder.
};

// Battery. HARD floor, never a cost term. Traces to: MR-251 (90 min endurance). Model is NOT validated.
struct BatteryConfig {
  bool enabled = false;
};

struct SearchConfig {
  bool use_heuristic = true;          // false => Dijkstra (h = 0)
  std::size_t max_nodes = 1u << 21;   // hard memory bound on search labels. TBD - set from Orin measurements.
  std::size_t max_expansions = 0;     // 0 = unlimited. TBD - set from Orin measurements.
};

struct TraverseConfig {
  Mode mode = Mode::Fastest;
  SlopeLimits slope;
  SpeedModel speed;
  CostModel cost;
  SunConfig sun;
  BatteryConfig battery;
  SearchConfig search;

  static TraverseConfig fastest() {
    TraverseConfig c;
    c.mode = Mode::Fastest;
    c.slope = {25.0, 25.0};
    c.cost.k = 0.0;
    return c;
  }
  static TraverseConfig safest() {
    TraverseConfig c;
    c.mode = Mode::Safest;
    c.slope = {16.0, 12.0};
    c.cost.k = 4.0;
    c.cost.hw = 0.7;
    return c;
  }
};

}  // namespace sparrow
