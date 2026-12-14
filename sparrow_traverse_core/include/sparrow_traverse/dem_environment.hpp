// dem_environment.hpp - the SPARROW cost model on a height grid. No ROS, no GDAL.
// Traces to: MR-233 (climb slope), MR-231 (cross-slope / tip-over), MR-241 (speed), MR-251 (battery),
//            MR-551 (keep-out / geofence cells), shadows = TBD requirement.
// The environment holds references: grid, sun schedule and battery model must outlive it.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>
#include "sparrow_traverse/battery_model.hpp"
#include "sparrow_traverse/config.hpp"
#include "sparrow_traverse/height_grid.hpp"
#include "sparrow_traverse/space_time_astar.hpp"
#include "sparrow_traverse/sunlight.hpp"

namespace sparrow {

struct EdgeMetrics {
  double len = 0;                // horizontal length, m
  double slope_deg = 0;          // signed along-track slope over the whole edge (+ uphill)
  double max_abs_slope_deg = 0;  // max |slope| over end and mid samples (knight) - used for the limit and q
  double cross_deg = 0;          // max over the two endpoints
  double q = 0;
  double speed = 0;              // m/s
  double time_s = 0;
  double cost = 0;
};

class DemEnvironment final : public IEnvironment {
 public:
  static constexpr int kMoves[16][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1},
                                        {2, 1}, {2, -1}, {-2, 1}, {-2, -1}, {1, 2}, {1, -2}, {-1, 2}, {-1, -2}};

  DemEnvironment(const HeightGrid& g, const TraverseConfig& cfg, std::vector<std::uint8_t> keepout = {},
                 const SunlightSchedule* sun = nullptr, const IBatteryModel* battery = nullptr)
      : g_(g), cfg_(cfg), keep_(std::move(keepout)), sun_(sun), bat_(battery) {
    if (keep_.empty()) keep_.assign(std::size_t(g.w) * g.h, 0);
    computeGradients(g_, gx_, gy_);
    std::vector<float> slope(gx_.size());
    for (std::size_t i = 0; i < slope.size(); ++i)
      slope[i] = float(std::atan(std::hypot(double(gx_[i]), double(gy_[i]))) * kRad2Deg);
    hazard_ = maxFilter(slope, g.w, g.h, cfg_.cost.hazard_radius_cells);
    vmax_ = cfg_.speed.v0 * std::max(1.0, 1.0 + cfg_.speed.downhill_gain);
    for (int k = 0; k < 16; ++k) geom_[k] = moveGeom(kMoves[k][0], kMoves[k][1]);
    auto tanLimit = [](double deg) { return deg >= 89.0 ? 1e300 : std::tan(deg / kRad2Deg) * (1.0 + 1e-6); };
    tanClimb_ = tanLimit(cfg_.slope.climb_deg); tanCross_ = tanLimit(cfg_.slope.cross_deg);
  }

  // Speed vs signed along-track slope (public for unit tests).
  double speedAt(double s_deg) const {
    const SpeedModel& m = cfg_.speed;
    if (s_deg >= 0) return m.v0 * std::max(m.uphill_min_frac, 1.0 - m.uphill_gain * s_deg / m.slope_ref_deg);
    return m.v0 * (1.0 + m.downhill_gain * std::min(1.0, -s_deg / m.slope_ref_deg));
  }

  bool keepOut(int x, int y) const { return keep_[g_.idx(x, y)] != 0; }

  // Evaluate one move. Returns false if the move is geometrically blocked (keep-out, corner cut, slope limit).
  // Per-move geometry that depends only on (dx,dy): computed once per environment instead of per edge. Same expressions
  // as before, so every result is bit-identical.
  struct MoveGeom { double dist, hx, hy, px, py; };
  static MoveGeom moveGeom(int dx, int dy) {
    MoveGeom g;
    g.dist = std::hypot(double(dx), double(dy));
    g.hx = dx / g.dist; g.hy = dy / g.dist; g.px = -g.hy; g.py = g.hx;
    return g;
  }
  bool evaluateEdge(int x, int y, int dx, int dy, EdgeMetrics& m) const { return evaluateEdge(x, y, dx, dy, moveGeom(dx, dy), m); }
  bool evaluateEdge(int x, int y, int dx, int dy, const MoveGeom& mg, EdgeMetrics& m) const {
    const int x2 = x + dx, y2 = y + dy;
    if (!g_.in(x2, y2) || keepOut(x2, y2)) return false;
    const int adx = std::abs(dx), ady = std::abs(dy);
    const int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
    const bool knight = (adx == 2 || ady == 2);
    if (!knight && adx == 1 && ady == 1) {
      if (keepOut(x + dx, y) || keepOut(x, y + dy)) return false;  // blocked corner cut
    } else if (knight) {
      int c1x, c1y, c2x, c2y;  // the two cells the segment passes between
      if (adx == 2) { c1x = x + sx; c1y = y;      c2x = x + sx; c2y = y + sy; }
      else          { c1x = x;      c1y = y + sy; c2x = x + sx; c2y = y + sy; }
      if (keepOut(c1x, c1y) || keepOut(c2x, c2y)) return false;
    }
    const double dist = mg.dist;
    m.len = g_.cell * dist;
    const double za = g_.at(x, y), zb = g_.at(x2, y2);
    // Cheap early rejects, before any arctangent: a move whose rise/run or cross-gradient is clearly past the tangent of
    // its limit (1e-6 relative margin, so only moves the exact test would also reject) can never be accepted.
    if (std::fabs(zb - za) > tanClimb_ * m.len) return false;
    {
      const std::size_t i0 = g_.idx(x, y), i1 = g_.idx(x2, y2);
      if (std::fabs(double(gx_[i0]) * mg.px + double(gy_[i0]) * mg.py) > tanCross_ ||
          std::fabs(double(gx_[i1]) * mg.px + double(gy_[i1]) * mg.py) > tanCross_) return false;
    }
    m.slope_deg = std::atan2(zb - za, m.len) * kRad2Deg;
    m.max_abs_slope_deg = std::fabs(m.slope_deg);
    if (knight) {
      const double zm = g_.bilinear(x + 0.5 * dx, y + 0.5 * dy);
      const double s1 = std::atan2(zm - za, 0.5 * m.len) * kRad2Deg;
      const double s2 = std::atan2(zb - zm, 0.5 * m.len) * kRad2Deg;
      m.max_abs_slope_deg = std::max({m.max_abs_slope_deg, std::fabs(s1), std::fabs(s2)});
    }
    const double px = mg.px, py = mg.py;  // heading perpendicular
    auto crossAt = [&](int cx, int cy) {
      const std::size_t i = g_.idx(cx, cy);
      return std::fabs(std::atan(double(gx_[i]) * px + double(gy_[i]) * py)) * kRad2Deg;
    };
    m.cross_deg = std::max(crossAt(x, y), crossAt(x2, y2));
    if (m.max_abs_slope_deg > cfg_.slope.climb_deg || m.cross_deg > cfg_.slope.cross_deg) return false;
    m.speed = speedAt(m.slope_deg);
    m.time_s = m.len / m.speed;
    const double hz = cfg_.cost.hw * double(hazard_[g_.idx(x2, y2)]);
    m.q = std::max({m.max_abs_slope_deg, m.cross_deg, hz}) / cfg_.cost.q_ref_deg;
    m.cost = m.time_s * (1.0 + cfg_.cost.k * m.q * m.q);
    return true;
  }

  // ---- IEnvironment ----
  int width() const override { return g_.w; }
  int height() const override { return g_.h; }
  bool timeDependent() const override { return sun_ != nullptr; }
  // Sun clock offset: plan slot t maps to schedule slot t + offset (mission clock at plan time).
  void setSunSlotOffset(int nslots) { sun_offset_ = nslots; }
  int horizon() const override { return sun_ ? std::max(1, sun_->horizon() - sun_offset_) : 1; }
  bool cellFree(int x, int y) const override { return g_.in(x, y) && !keepOut(x, y); }
  bool batteryEnabled() const override { return bat_ != nullptr; }
  double initialBattery() const override { return bat_ ? bat_->initialWh() : 0.0; }

  void expand(const State& s, double battery, std::vector<Edge>& out) const override {
    out.clear();
    for (int k = 0; k < 16; ++k) {
      const auto& mv = kMoves[k];
      EdgeMetrics m;
      if (!evaluateEdge(s.x, s.y, mv[0], mv[1], geom_[k], m)) continue;
      const int nslots = std::max(1, int(std::lround(m.time_s / cfg_.sun.slot_s)));
      const int tn = s.t + nslots;
      const int x2 = s.x + mv[0], y2 = s.y + mv[1];
      bool lit = false;
      if (sun_) {
        if (tn >= horizon()) continue;
        lit = sun_->lit(x2, y2, tn + sun_offset_);
        if (!lit) continue;  // may occupy a cell only if lit at the slot it arrives
      }
      double nb = 0.0;
      if (bat_) {
        BatteryEdgeInfo info{m.time_s, m.speed, m.slope_deg, m.len, lit, false};
        nb = bat_->next(battery, info);
        if (nb < bat_->floorWh()) continue;  // HARD floor
      }
      out.push_back({{x2, y2, tn}, m.cost, nb, false});
    }
    if (sun_) {  // wait: only on cells lit at the next slot
      const int tn = s.t + 1;
      if (tn < horizon() && sun_->lit(s.x, s.y, tn + sun_offset_)) {
        double nb = 0.0;
        if (bat_) {
          BatteryEdgeInfo info{cfg_.sun.slot_s, 0.0, 0.0, 0.0, true, true};
          nb = bat_->next(battery, info);
          if (nb < bat_->floorWh()) return;
        }
        out.push_back({{s.x, s.y, tn}, cfg_.sun.slot_s, nb, true});
      }
    }
  }

  double heuristic(int x, int y, int gx, int gy) const override {
    return g_.cell * std::hypot(double(x - gx), double(y - gy)) / vmax_;
  }

  const HeightGrid& grid() const { return g_; }
  const TraverseConfig& config() const { return cfg_; }
  const SunlightSchedule* sun() const { return sun_; }
  const IBatteryModel* battery() const { return bat_; }
  float hazardDeg(int x, int y) const { return hazard_[g_.idx(x, y)]; }

 private:
  static constexpr double kRad2Deg = 57.295779513082320876798;
  const HeightGrid& g_;
  TraverseConfig cfg_;
  std::vector<std::uint8_t> keep_;
  const SunlightSchedule* sun_;
  const IBatteryModel* bat_;
  std::vector<float> gx_, gy_, hazard_;
  double vmax_;
  MoveGeom geom_[16];
  double tanClimb_ = 1e300, tanCross_ = 1e300;
  int sun_offset_ = 0;
};

}  // namespace sparrow
