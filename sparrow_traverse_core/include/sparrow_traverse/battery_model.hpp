// battery_model.hpp - swappable battery model. The floor is a HARD feasibility bound, never a cost.
// Traces to: MR-251 (90 min endurance at max payload power). NO validated model exists.
#pragma once
#include <algorithm>
#include <cmath>

namespace sparrow {

struct BatteryEdgeInfo {
  double duration_s = 0;  // physical duration of the action (edge time, or one slot for a wait)
  double speed_mps = 0;   // 0 for a wait
  double slope_deg = 0;   // signed along-track slope, + uphill
  double len_m = 0;
  bool lit = false;       // arrival cell lit (only ever true when sunlight is enabled)
  bool wait = false;
};

class IBatteryModel {
 public:
  virtual ~IBatteryModel() = default;
  virtual double initialWh() const = 0;
  virtual double floorWh() const = 0;     // HARD floor: a move whose result is below this is infeasible
  virtual double capacityWh() const = 0;
  // State of charge after the action (clamped to capacity). Caller rejects the move if result < floorWh().
  virtual double next(double soc_wh, const BatteryEdgeInfo& e) const = 0;
};

// Every parameter is a placeholder. TBD - placeholder, not a measurement.
struct PlaceholderBatteryParams {
  double capacity_wh = 330.0;   // TBD - placeholder, not a measurement (ConOps sizing estimate, unvalidated)
  double initial_wh = 330.0;    // TBD - placeholder, not a measurement
  double floor_wh = 66.0;       // TBD - placeholder, not a measurement (20% reserve)
  double mass_kg = 20.0;        // TBD - placeholder, not a measurement (mass limit, not as-built mass)
  double gravity = 9.81;        // TBD - placeholder, not a measurement (Earth test bed)
  double rolling_coeff = 0.25;  // TBD - placeholder, not a measurement (sand)
  double drivetrain_eff = 0.6;  // TBD - placeholder, not a measurement
  double base_load_w = 60.0;    // TBD - placeholder, not a measurement (compute+sensors+payload)
  double solar_gain_w = 40.0;   // TBD - placeholder, not a measurement (only when lit)
};

class PlaceholderBatteryModel final : public IBatteryModel {
 public:
  explicit PlaceholderBatteryModel(PlaceholderBatteryParams p = {}) : p_(p) {}
  double initialWh() const override { return p_.initial_wh; }
  double floorWh() const override { return p_.floor_wh; }
  double capacityWh() const override { return p_.capacity_wh; }
  double next(double soc, const BatteryEdgeInfo& e) const override {
    double power = p_.base_load_w;
    if (!e.wait) {
      const double s = e.slope_deg * 3.14159265358979323846 / 180.0;
      const double mech = p_.mass_kg * p_.gravity * e.speed_mps * (p_.rolling_coeff * std::cos(s) + std::sin(s));
      power += std::max(0.0, mech) / p_.drivetrain_eff;  // no regeneration assumed
    }
    if (e.lit) power -= p_.solar_gain_w;
    return std::min(p_.capacity_wh, soc - power * e.duration_s / 3600.0);
  }
  const PlaceholderBatteryParams& params() const { return p_; }
  void setInitialWh(double wh) { p_.initial_wh = std::min(wh, p_.capacity_wh); }  // live state of charge
 private:
  PlaceholderBatteryParams p_;
};

}  // namespace sparrow
