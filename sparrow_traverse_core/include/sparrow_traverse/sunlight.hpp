// sunlight.hpp - precomputed lit masks. Time-varying hard obstacles (shadows).
// Slot t uses sun position floor(t*nK/horizon). Sun azimuth sweeps 360 deg over the horizon (demo-scale clock).
// Traces to: ConOps moving-shadow hazard scenario; TBD requirement id.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "sparrow_traverse/config.hpp"
#include "sparrow_traverse/height_grid.hpp"

namespace sparrow {

class SunlightSchedule {
 public:
  SunlightSchedule(const HeightGrid& g, const SunConfig& c) : w_(g.w), h_(g.h), nK_(c.n_sun), horizon_(c.horizon_slots) {
    masks_.assign(std::size_t(nK_) * w_ * h_, 0);
    std::vector<float> gx, gy;
    computeGradients(g, gx, gy);
    float zmax = g.z.empty() ? 0.f : g.z[0];
    for (float v : g.z) zmax = std::max(zmax, v);
    const double el = c.elevation_deg * kPi / 180.0;
    const double tanEl = std::tan(el), cosEl = std::cos(el), sinEl = std::sin(el);
    for (int k = 0; k < nK_; ++k) {
      const double az = 2.0 * kPi * k / nK_;
      const double cx = std::cos(az), cy = std::sin(az);
      for (int y = 0; y < h_; ++y)
        for (int x = 0; x < w_; ++x) {
          const std::size_t i = g.idx(x, y);
          // terminator: surface must face the sun. n = (-gx, -gy, 1)/|.|, s = (cosEl cx, cosEl cy, sinEl)
          const double nn = std::sqrt(double(gx[i]) * gx[i] + double(gy[i]) * gy[i] + 1.0);
          const double facing = (-double(gx[i]) * cosEl * cx - double(gy[i]) * cosEl * cy + sinEl) / nn;
          if (facing <= 0.0) continue;
          const double z0 = g.at(x, y);
          bool blocked = false;
          for (int s = 1;; ++s) {
            const double px = x + s * cx, py = y + s * cy;
            if (px < 0 || py < 0 || px > w_ - 1 || py > h_ - 1) break;  // left the map: nothing more can block
            const double zr = z0 + s * g.cell * tanEl;
            if (zr > double(zmax)) break;
            if (g.bilinear(px, py) > zr) { blocked = true; break; }
          }
          if (!blocked) masks_[std::size_t(k) * w_ * h_ + i] = 1;
        }
    }
  }
  int horizon() const { return horizon_; }
  int maskIndex(int slot) const { return std::min(nK_ - 1, std::max(0, slot) * nK_ / horizon_); }
  bool lit(int x, int y, int slot) const {
    return masks_[std::size_t(maskIndex(slot)) * w_ * h_ + std::size_t(y) * w_ + x] != 0;
  }
  std::size_t bytes() const { return masks_.size(); }
  double litFraction(int k) const {
    std::size_t n = 0;
    for (std::size_t i = 0; i < std::size_t(w_) * h_; ++i) n += masks_[std::size_t(k) * w_ * h_ + i];
    return double(n) / double(std::size_t(w_) * h_);
  }
 private:
  static constexpr double kPi = 3.14159265358979323846;
  int w_, h_, nK_, horizon_;
  std::vector<std::uint8_t> masks_;
};

}  // namespace sparrow
