// path_smoothing.hpp - turn a grid path into a drivable polyline and CHECK its curvature.
//
// A raw grid path has heading discontinuities at every turn: a front-axle Ackermann rover cannot follow it.
// Method (deterministic, geometric): replace each corner with a circular fillet of radius r_min (the minimum
// turn radius; MR-621 requires <= 1 m in the wheel configuration). A fillet needs tangent length
// T = R*tan(dtheta/2) on both adjacent segments. If the segments are too short to hold it (neighbouring
// corners share a segment, so each corner may use at most half of it), the achieved radius is
// R = avail/tan(dtheta/2) < r_min, and that corner is REPORTED as a violation (curvature 1/R > 1/r_min).
// Nothing is silently accepted: violations are listed, never hidden.
//
// Smoothing cuts corners, so the smoothed path can leave the corridor the planner validated. checkSmoothedPath()
// re-tests the sampled path against keep-out cells and the along-track slope limit and reports hits.
// Cross-slope is NOT re-checked on the smoothed path (TBD).
// Traces to: MR-621 (min turn radius <= 1 m, wheel config), MR-622 (track-config steering method: TBD),
//            MR-233 (slope limit re-check).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "sparrow_traverse/config.hpp"
#include "sparrow_traverse/height_grid.hpp"
#include "sparrow_traverse/space_time_astar.hpp"

namespace sparrow {

struct Vec2 {
  double x = 0, y = 0;
};

struct CornerViolation {
  int vertex = 0;            // index in the de-duplicated input polyline
  Vec2 at;                   // corner location (map-frame metres)
  double turn_deg = 0;       // heading change at the corner
  double available_radius_m = 0;  // largest fillet radius the adjacent segments can hold
  double curvature = 0;      // 1 / available_radius (1/m)
  double needed_tangent_m = 0;    // tangent length a fillet of r_min needs
  double available_tangent_m = 0;
};

struct SmoothedPath {
  std::vector<Vec2> pts;        // dense samples (<= step apart), map-frame metres
  std::vector<double> kappa;    // curvature (1/m) at each sample: 0 on straights, 1/R on arcs
  std::vector<double> s;        // cumulative arc length, m
  std::vector<CornerViolation> violations;  // corners whose curvature exceeds 1/r_min
  double max_curvature = 0;
  double length_m = 0;
  int corners = 0;              // corners that needed a fillet
};

// Cell path -> map-frame metres, dropping wait repeats and merging collinear points.
inline std::vector<Vec2> pathToMetres(const HeightGrid& g, const std::vector<PathNode>& path) {
  std::vector<Vec2> out;
  for (const PathNode& n : path) {
    Vec2 p{g.origin_x + n.s.x * g.cell, g.origin_y + n.s.y * g.cell};
    if (!out.empty() && std::fabs(out.back().x - p.x) < 1e-9 && std::fabs(out.back().y - p.y) < 1e-9) continue;
    out.push_back(p);
  }
  std::vector<Vec2> clean;
  for (const Vec2& p : out) {
    while (clean.size() >= 2) {
      const Vec2& a = clean[clean.size() - 2];
      const Vec2& b = clean.back();
      const double cross = (b.x - a.x) * (p.y - b.y) - (b.y - a.y) * (p.x - b.x);
      const double dot = (b.x - a.x) * (p.x - b.x) + (b.y - a.y) * (p.y - b.y);
      if (std::fabs(cross) < 1e-9 && dot > 0) clean.pop_back();  // b is collinear: drop it
      else break;
    }
    clean.push_back(p);
  }
  return clean;
}

inline SmoothedPath smoothPath(const std::vector<Vec2>& poly, double r_min, double step_m = 0.1) {
  SmoothedPath out;
  const std::size_t n = poly.size();
  if (n == 0) return out;
  auto push = [&](Vec2 p, double k) {
    if (!out.pts.empty()) {
      const double d = std::hypot(p.x - out.pts.back().x, p.y - out.pts.back().y);
      out.s.push_back(out.s.back() + d);
    } else {
      out.s.push_back(0.0);
    }
    out.pts.push_back(p);
    out.kappa.push_back(k);
    out.max_curvature = std::max(out.max_curvature, k);
  };
  if (n == 1) { push(poly[0], 0); return out; }

  auto len = [&](std::size_t i) { return std::hypot(poly[i + 1].x - poly[i].x, poly[i + 1].y - poly[i].y); };
  // Per-vertex fillet geometry (interior vertices only).
  struct Fillet { bool active = false; Vec2 A, B, C; double R = 0, sweep = 0; int sign = 1; double a0 = 0; };
  std::vector<Fillet> f(n);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double Lp = len(i - 1), Ln = len(i);
    if (Lp < 1e-12 || Ln < 1e-12) continue;
    const Vec2 u{(poly[i].x - poly[i - 1].x) / Lp, (poly[i].y - poly[i - 1].y) / Lp};
    const Vec2 v{(poly[i + 1].x - poly[i].x) / Ln, (poly[i + 1].y - poly[i].y) / Ln};
    const double c = std::min(1.0, std::max(-1.0, u.x * v.x + u.y * v.y));
    const double dth = std::acos(c);
    if (dth < 1e-9) continue;
    const double capP = (i - 1 == 0) ? Lp : 0.5 * Lp;
    const double capN = (i + 1 == n - 1) ? Ln : 0.5 * Ln;
    const double avail = std::min(capP, capN);
    // Clamp the half-angle just below 90 deg: a reversal (cusp) has tan -> infinity, which would make the
    // tangent length unbounded. With the clamp a cusp becomes a very tight arc that is REPORTED as a violation.
    const double tn = std::tan(std::min(0.5 * dth, 1.5707963267948966 - 1e-3));
    const double need = r_min * tn;
    double R = r_min;
    ++out.corners;
    if (need > avail) R = avail / tn;
    if (R < r_min - 1e-9) {
      CornerViolation cv;
      cv.vertex = int(i);
      cv.at = poly[i];
      cv.turn_deg = dth * 57.295779513082320876798;
      cv.available_radius_m = R;
      cv.curvature = 1.0 / R;
      cv.needed_tangent_m = need;
      cv.available_tangent_m = avail;
      out.violations.push_back(cv);
    }
    const double T = R * tn;
    Fillet& fl = f[i];
    fl.active = true;
    fl.R = R;
    fl.A = {poly[i].x - u.x * T, poly[i].y - u.y * T};
    fl.B = {poly[i].x + v.x * T, poly[i].y + v.y * T};
    const double cross = u.x * v.y - u.y * v.x;
    fl.sign = cross >= 0 ? 1 : -1;
    const Vec2 nrm{-fl.sign * u.y, fl.sign * u.x};  // toward the inside of the turn
    fl.C = {fl.A.x + nrm.x * R, fl.A.y + nrm.y * R};
    fl.a0 = std::atan2(fl.A.y - fl.C.y, fl.A.x - fl.C.x);
    fl.sweep = dth;
  }

  Vec2 cur = poly[0];
  push(cur, 0.0);
  for (std::size_t i = 1; i < n; ++i) {
    const Vec2 target = (i + 1 < n && f[i].active) ? f[i].A : poly[i];
    const double d = std::hypot(target.x - cur.x, target.y - cur.y);
    const int k = std::min(1000000, std::max(1, int(std::ceil(d / step_m))));  // hard bound: never run away
    for (int j = 1; j <= k; ++j) push({cur.x + (target.x - cur.x) * j / k, cur.y + (target.y - cur.y) * j / k}, 0.0);
    if (i + 1 < n && f[i].active) {
      const Fillet& fl = f[i];
      const double arc = fl.R * fl.sweep;
      const int m = std::max(2, int(std::ceil(arc / step_m)));
      for (int j = 1; j <= m; ++j) {
        const double a = fl.a0 + fl.sign * fl.sweep * j / m;
        push({fl.C.x + fl.R * std::cos(a), fl.C.y + fl.R * std::sin(a)}, 1.0 / fl.R);
      }
      cur = fl.B;
    } else {
      cur = poly[i];
    }
  }
  out.length_m = out.s.back();
  return out;
}

struct SmoothedCheck {
  int keepout_hits = 0;       // samples inside a keep-out cell
  int slope_hits = 0;         // consecutive-sample along-track slopes above the limit
  double max_slope_deg = 0;
  bool ok() const { return keepout_hits == 0 && slope_hits == 0; }
};

// Re-test the smoothed samples against hard constraints (keepout may be null).
inline SmoothedCheck checkSmoothedPath(const HeightGrid& g, const std::vector<std::uint8_t>* keepout,
                                       const SlopeLimits& lim, const SmoothedPath& p) {
  SmoothedCheck c;
  auto cell = [&](const Vec2& q, double& fx, double& fy) {
    fx = (q.x - g.origin_x) / g.cell;
    fy = (q.y - g.origin_y) / g.cell;
  };
  double pz = 0;
  for (std::size_t i = 0; i < p.pts.size(); ++i) {
    double fx, fy;
    cell(p.pts[i], fx, fy);
    const int ix = int(std::lround(fx)), iy = int(std::lround(fy));
    if (keepout && g.in(ix, iy) && (*keepout)[g.idx(ix, iy)]) ++c.keepout_hits;
    const double z = g.bilinear(fx, fy);
    if (i > 0) {
      const double ds = p.s[i] - p.s[i - 1];
      if (ds > 1e-9) {
        const double sd = std::fabs(std::atan2(z - pz, ds)) * 57.295779513082320876798;
        c.max_slope_deg = std::max(c.max_slope_deg, sd);
        if (sd > lim.climb_deg) ++c.slope_hits;
      }
    }
    pz = z;
  }
  return c;
}

}  // namespace sparrow
