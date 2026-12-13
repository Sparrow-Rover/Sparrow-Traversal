// curvature_report - plan a path on a synthetic terrain, smooth it, and print every corner above the
// Ackermann limit. Usage: curvature_report [cell_m=5] [r_min=1.0]
#include <cstdio>
#include <cstdlib>
#include "sparrow_traverse/dem_environment.hpp"
#include "sparrow_traverse/path_smoothing.hpp"
#include "sparrow_traverse/terrain_gen.hpp"
using namespace sparrow;
int main(int argc, char** argv) {
  const double cell = argc > 1 ? std::atof(argv[1]) : 5.0;
  const double rmin = argc > 2 ? std::atof(argv[2]) : 1.0;
  TerrainParams tp;
  tp.w = tp.h = 96;
  tp.cell = cell;
  tp.noise_amp_m = 6.0 * (cell / 5.0);  // keep slopes comparable when only the cell size changes
  tp.ridge = true;
  tp.ridge_height_m = 60.0 * (cell / 5.0);
  tp.noise_scale_cells = 16;
  HeightGrid g = generateTerrain(tp);
  DemEnvironment env(g, TraverseConfig::fastest());
  SearchWorkspace ws(1u << 21);
  auto r = planSpaceTime(env, 4, 10, 90, 12, ws);
  std::printf("status=%s cost=%.2f s expanded=%zu path cells=%zu\n", toString(r.status), r.cost, r.expanded, r.path.size());
  if (r.status != SearchStatus::Found) return 1;
  auto poly = pathToMetres(g, r.path);
  auto s = smoothPath(poly, rmin, 0.05);
  auto chk = checkSmoothedPath(g, nullptr, TraverseConfig::fastest().slope, s);
  std::printf("cell=%.2f m r_min=%.2f m | polyline vertices=%zu corners=%d length=%.1f m | max curvature %.2f /m\n", cell,
              rmin, poly.size(), s.corners, s.length_m, s.max_curvature);
  std::printf("curvature violations (> %.2f /m): %zu of %d corners\n", 1.0 / rmin, s.violations.size(), s.corners);
  for (std::size_t i = 0; i < s.violations.size() && i < 12; ++i) {
    const auto& v = s.violations[i];
    std::printf("  corner %3d at (%.1f, %.1f) turn %.1f deg: tangent needed %.2f m, available %.2f m -> radius %.2f m, curvature %.2f /m\n",
                v.vertex, v.at.x, v.at.y, v.turn_deg, v.needed_tangent_m, v.available_tangent_m, v.available_radius_m, v.curvature);
  }
  if (s.violations.size() > 12) std::printf("  ... %zu more\n", s.violations.size() - 12);
  std::printf("smoothed path re-check: max slope %.1f deg, slope hits %d\n", chk.max_slope_deg, chk.slope_hits);
  return 0;
}
