// terrain_gen.hpp - deterministic synthetic terrain (ridge with a gap, craters, value noise) for tests/benchmarks.
// Own PRNG/hash (not std distributions) so output is identical across compilers and platforms.
#pragma once
#include <cmath>
#include <cstdint>
#include "sparrow_traverse/height_grid.hpp"

namespace sparrow {

struct Rng {  // splitmix64
  std::uint64_t s;
  explicit Rng(std::uint64_t seed) : s(seed) {}
  std::uint64_t next() {
    std::uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
  }
  double uniform() { return double(next() >> 11) / 9007199254740992.0; }  // [0,1)
  int range(int lo, int hi) { return lo + int(next() % std::uint64_t(hi - lo + 1)); }  // inclusive
};

struct TerrainParams {
  int w = 96, h = 96;
  double cell = 5.0;           // m
  std::uint64_t seed = 1;
  double noise_amp_m = 14.0;   // value-noise amplitude
  double noise_scale_cells = 16.0;
  bool ridge = true;
  double ridge_height_m = 60.0;
  int ridge_half_width_cells = 3;
  double gap_lo = 0.45, gap_hi = 0.55;  // gap as fraction of the grid height
  int n_craters = 4;
};

namespace detail {
inline double hash01(std::uint64_t seed, int ix, int iy) {
  Rng r(seed ^ (std::uint64_t(std::uint32_t(ix)) * 0x9E3779B1ULL) ^ (std::uint64_t(std::uint32_t(iy)) << 32) * 0x85EBCA6BULL);
  return r.uniform();
}
inline double smooth(double t) { return t * t * (3 - 2 * t); }
inline double valueNoise(std::uint64_t seed, double x, double y) {
  const int x0 = int(std::floor(x)), y0 = int(std::floor(y));
  const double fx = smooth(x - x0), fy = smooth(y - y0);
  const double a = hash01(seed, x0, y0), b = hash01(seed, x0 + 1, y0);
  const double c = hash01(seed, x0, y0 + 1), d = hash01(seed, x0 + 1, y0 + 1);
  return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy;
}
}  // namespace detail

inline HeightGrid generateTerrain(const TerrainParams& p) {
  HeightGrid g(p.w, p.h, p.cell);
  Rng rng(p.seed * 7919u + 13u);
  struct Crater { double cx, cy, r, depth; };
  std::vector<Crater> craters;
  for (int i = 0; i < p.n_craters; ++i)
    craters.push_back({rng.uniform() * p.w, rng.uniform() * p.h, 5.0 + rng.uniform() * 7.0, 3.0 + rng.uniform() * 5.0});
  const double rx = 0.5 * p.w;
  for (int y = 0; y < p.h; ++y)
    for (int x = 0; x < p.w; ++x) {
      double z = p.noise_amp_m * (detail::valueNoise(p.seed, x / p.noise_scale_cells, y / p.noise_scale_cells) +
                                   0.35 * detail::valueNoise(p.seed + 17, x / (0.4 * p.noise_scale_cells), y / (0.4 * p.noise_scale_cells)));
      for (const Crater& c : craters) {
        const double d = std::hypot(x - c.cx, y - c.cy) / c.r;
        if (d < 1.0) z -= c.depth * (1.0 - d * d);          // bowl
        else if (d < 1.4) z += 0.25 * c.depth * std::exp(-std::pow((d - 1.0) / 0.2, 2));  // rim
      }
      if (p.ridge) {
        const double dx = std::fabs(x - rx) / p.ridge_half_width_cells;
        double prof = dx < 1.0 ? 1.0 : std::max(0.0, 1.0 - (dx - 1.0) / 0.6);
        const double fy = double(y) / p.h;
        const double gapMask = (fy >= p.gap_lo && fy <= p.gap_hi) ? 0.0 : 1.0;
        // soften the gap edges over ~2 cells
        const double edge = std::min(std::fabs(fy - p.gap_lo), std::fabs(fy - p.gap_hi)) * p.h;
        const double soft = (fy >= p.gap_lo && fy <= p.gap_hi) ? 0.0 : std::min(1.0, edge / 2.0);
        (void)gapMask;
        z += p.ridge_height_m * prof * soft;
      }
      g.z[g.idx(x, y)] = float(z);
    }
  return g;
}

}  // namespace sparrow
