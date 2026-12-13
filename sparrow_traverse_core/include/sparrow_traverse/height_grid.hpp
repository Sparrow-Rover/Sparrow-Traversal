// height_grid.hpp - plain height grid {w,h,cell,z[]}; no GDAL, no ROS.
// Axes: x = east (column), y = north (row index increasing), ENU local metres, origin = centre of cell (0,0).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace sparrow {

struct HeightGrid {
  int w = 0, h = 0;
  double cell = 1.0;                 // metres per cell
  double origin_x = 0.0, origin_y = 0.0;  // ENU metres of the centre of cell (0,0) in the map frame
  std::vector<float> z;              // metres, row-major, size w*h

  HeightGrid() = default;
  HeightGrid(int w_, int h_, double cell_) : w(w_), h(h_), cell(cell_), z(std::size_t(w_) * std::size_t(h_), 0.f) {}

  std::size_t idx(int x, int y) const { return std::size_t(y) * std::size_t(w) + std::size_t(x); }
  bool in(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h; }
  double at(int x, int y) const { return double(z[idx(x, y)]); }

  // Bilinear sample in cell coordinates; clamped to the grid.
  double bilinear(double fx, double fy) const {
    fx = std::min(std::max(fx, 0.0), double(w - 1));
    fy = std::min(std::max(fy, 0.0), double(h - 1));
    const int x0 = int(std::floor(fx)), y0 = int(std::floor(fy));
    const int x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
    const double ax = fx - x0, ay = fy - y0;
    const double a = at(x0, y0) * (1 - ax) + at(x1, y0) * ax;
    const double b = at(x0, y1) * (1 - ax) + at(x1, y1) * ax;
    return a * (1 - ay) + b * ay;
  }
};

// Central-difference gradient dz/dx, dz/dy (unitless rise/run); one-sided at the border.
inline void computeGradients(const HeightGrid& g, std::vector<float>& gx, std::vector<float>& gy) {
  gx.assign(std::size_t(g.w) * g.h, 0.f);
  gy.assign(std::size_t(g.w) * g.h, 0.f);
  for (int y = 0; y < g.h; ++y) {
    for (int x = 0; x < g.w; ++x) {
      const int xa = std::max(x - 1, 0), xb = std::min(x + 1, g.w - 1);
      const int ya = std::max(y - 1, 0), yb = std::min(y + 1, g.h - 1);
      gx[g.idx(x, y)] = float((g.at(xb, y) - g.at(xa, y)) / (double(xb - xa) * g.cell));
      gy[g.idx(x, y)] = float((g.at(x, yb) - g.at(x, ya)) / (double(yb - ya) * g.cell));
    }
  }
}

// Separable max filter of radius r (square window) over v (w*h).
inline std::vector<float> maxFilter(const std::vector<float>& v, int w, int h, int r) {
  std::vector<float> tmp(v.size()), out(v.size());
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      float m = v[std::size_t(y) * w + x];
      for (int d = -r; d <= r; ++d) {
        const int xx = x + d;
        if (xx >= 0 && xx < w) m = std::max(m, v[std::size_t(y) * w + xx]);
      }
      tmp[std::size_t(y) * w + x] = m;
    }
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      float m = tmp[std::size_t(y) * w + x];
      for (int d = -r; d <= r; ++d) {
        const int yy = y + d;
        if (yy >= 0 && yy < h) m = std::max(m, tmp[std::size_t(yy) * w + x]);
      }
      out[std::size_t(y) * w + x] = m;
    }
  return out;
}

}  // namespace sparrow
