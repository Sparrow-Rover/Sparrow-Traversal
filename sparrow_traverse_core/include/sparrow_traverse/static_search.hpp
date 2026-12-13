// static_search.hpp - plain 2D A* and Dijkstra over IEnvironment::expand, written independently of the
// space-time search, used ONLY as cross-checks. Ignores time and battery (use on static environments).
#pragma once
#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>
#include "sparrow_traverse/space_time_astar.hpp"

namespace sparrow {

struct StaticResult {
  bool found = false;
  double cost = 0.0;
  std::vector<std::pair<int, int>> path;
  std::size_t expanded = 0;
};

inline StaticResult staticSearch(const IEnvironment& env, int sx, int sy, int gx, int gy, bool use_heuristic) {
  StaticResult r;
  const int W = env.width(), H = env.height();
  if (!env.cellFree(sx, sy) || !env.cellFree(gx, gy)) return r;
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> dist(std::size_t(W) * H, inf);
  std::vector<int> parent(std::size_t(W) * H, -1);
  std::vector<char> closed(std::size_t(W) * H, 0);
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  auto id = [&](int x, int y) { return y * W + x; };
  dist[std::size_t(id(sx, sy))] = 0;
  pq.push({use_heuristic ? env.heuristic(sx, sy, gx, gy) : 0.0, id(sx, sy)});
  std::vector<Edge> edges;
  while (!pq.empty()) {
    const int u = pq.top().second;
    pq.pop();
    if (closed[std::size_t(u)]) continue;
    closed[std::size_t(u)] = 1;
    const int ux = u % W, uy = u / W;
    if (ux == gx && uy == gy) {
      r.found = true;
      r.cost = dist[std::size_t(u)];
      for (int v = u; v != -1; v = parent[std::size_t(v)]) r.path.push_back({v % W, v / W});
      std::reverse(r.path.begin(), r.path.end());
      return r;
    }
    ++r.expanded;
    env.expand({ux, uy, 0}, 0.0, edges);
    for (const Edge& e : edges) {
      if (e.wait) continue;
      const int v = id(e.to.x, e.to.y);
      const double nd = dist[std::size_t(u)] + e.cost;
      if (nd < dist[std::size_t(v)]) {
        dist[std::size_t(v)] = nd;
        parent[std::size_t(v)] = u;
        pq.push({nd + (use_heuristic ? env.heuristic(e.to.x, e.to.y, gx, gy) : 0.0), v});
      }
    }
  }
  return r;
}
inline StaticResult staticAStar(const IEnvironment& e, int sx, int sy, int gx, int gy) { return staticSearch(e, sx, sy, gx, gy, true); }
inline StaticResult staticDijkstra(const IEnvironment& e, int sx, int sy, int gx, int gy) { return staticSearch(e, sx, sy, gx, gy, false); }

}  // namespace sparrow
