// mock_environment.hpp - tiny 4-connected unit-cost environment used to verify the search itself.
#pragma once
#include <cstdlib>
#include <vector>
#include "sparrow_traverse/space_time_astar.hpp"

namespace sparrow {

class MockEnvironment final : public IEnvironment {
 public:
  MockEnvironment(int w, int h, int horizon, bool allow_wait = true)
      : w_(w), h_(h), horizon_(horizon), wait_(allow_wait), blocked_(std::size_t(w) * h, 0), gain_(std::size_t(w) * h, 0.0) {}
  void block(int x, int y) { blocked_[std::size_t(y) * w_ + x] = 1; }
  // cell (x,y) is unavailable for slots t0 <= t < t1
  void blockWindow(int x, int y, int t0, int t1) { windows_.push_back({x, y, t0, t1}); }
  // battery model: each move costs move_drain, each wait wait_drain, arriving on a charger cell adds its gain.
  void enableBattery(double initial, double floor, double move_drain, double wait_drain) {
    batt_ = true; init_ = initial; floor_ = floor; move_drain_ = move_drain; wait_drain_ = wait_drain;
  }
  void charger(int x, int y, double gain) { gain_[std::size_t(y) * w_ + x] = gain; }

  int width() const override { return w_; }
  int height() const override { return h_; }
  bool timeDependent() const override { return true; }  // the mock is always time-indexed
  int horizon() const override { return horizon_; }
  bool cellFree(int x, int y) const override { return x >= 0 && y >= 0 && x < w_ && y < h_ && !blocked_[std::size_t(y) * w_ + x]; }
  bool batteryEnabled() const override { return batt_; }
  double initialBattery() const override { return init_; }
  void expand(const State& s, double b, std::vector<Edge>& out) const override {
    out.clear();
    static const int d[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    const int tn = s.t + 1;
    if (tn >= horizon_) return;
    for (const auto& m : d) {
      const int x = s.x + m[0], y = s.y + m[1];
      if (!cellFree(x, y) || occupied(x, y, tn)) continue;
      double nb = b - move_drain_ + gain_[std::size_t(y) * w_ + x];
      if (batt_ && nb < floor_) continue;
      out.push_back({{x, y, tn}, 1.0, nb, false});
    }
    if (wait_ && !occupied(s.x, s.y, tn)) {
      double nb = b - wait_drain_;
      if (!batt_ || nb >= floor_) out.push_back({{s.x, s.y, tn}, 1.0, nb, true});
    }
  }
  double heuristic(int x, int y, int gx, int gy) const override { return double(std::abs(x - gx) + std::abs(y - gy)); }

 private:
  struct Win { int x, y, t0, t1; };
  bool occupied(int x, int y, int t) const {
    for (const Win& w : windows_) if (w.x == x && w.y == y && t >= w.t0 && t < w.t1) return true;
    return false;
  }
  int w_, h_, horizon_;
  bool wait_;
  std::vector<std::uint8_t> blocked_;
  std::vector<double> gain_;
  std::vector<Win> windows_;
  bool batt_ = false;
  double init_ = 0, floor_ = 0, move_drain_ = 0, wait_drain_ = 0;
};

}  // namespace sparrow
