// space_time_astar.hpp - header-only C++17 Space-Time A* (deterministic).
//
// Search key: (x, y, t). Each key holds a small set of labels (g-cost, battery) kept Pareto-optimal:
// a label is dropped if another at the same key has g <= and battery >=. Battery is a HARD feasibility
// bound enforced by the environment (infeasible edges are never emitted), never a cost term.
// If the environment is not time dependent, t is collapsed out of the key (pure 2D search).
//
// Memory is bounded by SearchWorkspace(max_nodes); the workspace is reused across plans so a plan does not
// allocate on the search hot path (only the returned path vector allocates).
// Traces to: MR-521 (replan <= 2 s; measured by the benchmark), MR-511 (planner plugin core).
#pragma once
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace sparrow {

struct State {
  int x = 0, y = 0, t = 0;
};

struct Edge {
  State to;
  double cost = 0.0;
  double battery = 0.0;  // state of charge after the edge (ignored if battery disabled)
  bool wait = false;
};

class IEnvironment {
 public:
  virtual ~IEnvironment() = default;
  virtual int width() const = 0;
  virtual int height() const = 0;
  virtual bool timeDependent() const = 0;
  virtual int horizon() const = 0;               // number of time slots (1 if not time dependent)
  virtual bool cellFree(int x, int y) const = 0; // in bounds and not keep-out
  virtual bool batteryEnabled() const = 0;
  virtual double initialBattery() const = 0;
  // Append every FEASIBLE edge from (s, battery) to out (out is cleared by the callee). Infeasible = blocked,
  // shadowed at arrival, or battery below the hard floor.
  virtual void expand(const State& s, double battery, std::vector<Edge>& out) const = 0;
  // Must be admissible and consistent.
  virtual double heuristic(int x, int y, int gx, int gy) const = 0;
};

enum class SearchStatus { Found, NoRoute, InvalidStart, InvalidGoal, NodeLimit, ExpansionLimit };

inline const char* toString(SearchStatus s) {
  switch (s) {
    case SearchStatus::Found: return "found";
    case SearchStatus::NoRoute: return "no_route";
    case SearchStatus::InvalidStart: return "invalid_start";
    case SearchStatus::InvalidGoal: return "invalid_goal";
    case SearchStatus::NodeLimit: return "node_limit";
    case SearchStatus::ExpansionLimit: return "expansion_limit";
  }
  return "?";
}

// Opt-in record of the search, for visualisation (off by default: no cost when SearchOptions::trace is null).
// One entry per EXPANDED node, in expansion order. A cell can appear more than once (different time / battery labels).
struct SearchTrace {
  std::size_t max_records = 600000;  // recording stops here (truncated = true); memory bound ~12 bytes per record
  bool truncated = false;
  std::vector<std::int32_t> x, y;    // cell of each expansion
  std::vector<std::int32_t> parent;  // index (into these arrays) of the node it was reached from; -1 = start
  std::vector<std::int32_t> rec_of_pool;  // internal: search-pool index -> record index
  void clear() { truncated = false; x.clear(); y.clear(); parent.clear(); rec_of_pool.clear(); }
  std::size_t size() const { return x.size(); }
};

struct SearchOptions {
  SearchTrace* trace = nullptr;    // optional: record every expansion (visualisation / debugging)
  bool use_heuristic = true;       // false => Dijkstra
  std::size_t max_expansions = 0;  // 0 = unlimited
  // Battery dominance tolerance (Wh). 0 = exact Pareto labels (optimal, but the label count can explode when
  // battery is enabled). eps > 0 drops a new label if an existing one is no costlier and has at least
  // (battery - eps): faster, but a route needing that last eps of charge can be missed. TBD - tune on the Orin.
  double battery_eps = 0.0;
};

struct PathNode {
  State s;
  double battery = 0.0;
  double cum_cost = 0.0;
  bool wait = false;  // true if this node was reached by a wait move
};

struct SearchResult {
  SearchStatus status = SearchStatus::NoRoute;
  double cost = 0.0;
  std::vector<PathNode> path;
  std::size_t expanded = 0;
  std::size_t generated = 0;
  std::size_t nodes_used = 0;     // labels stored
  std::size_t node_bytes = 0;     // nodes_used * sizeof(Node)
  double planning_ms = 0.0;
};

class SearchWorkspace {
 public:
  struct Node {
    double g, battery;
    std::uint64_t key;
    std::int32_t x, y, t, parent, next;
    std::uint8_t dead, wait;
  };
  // max_nodes is a HARD ceiling on stored labels, not an allocation: the pool and the hash table start at kInitialNodes
  // (reserved up front, so ordinary plans never allocate) and double on demand up to the ceiling. A huge ceiling
  // therefore costs nothing until a search actually needs the memory.
  static constexpr std::size_t kInitialNodes = std::size_t(1) << 21;
  explicit SearchWorkspace(std::size_t max_nodes, std::size_t initial_nodes = kInitialNodes) : max_nodes_(max_nodes) {
    const std::size_t init = std::max<std::size_t>(1, std::min(max_nodes_, initial_nodes));
    pool_.reserve(init);
    std::size_t cap = 64;  // at least one 8x8 tile block (see planSpaceTime slotOf)
    while (cap < 2 * init) cap <<= 1;
    table_.assign(cap, -1);
    mask_ = cap - 1;
    touched_.reserve(init);
    heap_.reserve(1024);
    edges_.reserve(32);
  }
  std::size_t maxNodes() const { return max_nodes_; }
  std::size_t bytesReserved() const {
    return pool_.capacity() * sizeof(Node) + table_.size() * sizeof(std::int32_t) + touched_.capacity() * sizeof(std::uint32_t);
  }

  // Internals (public so the header-only search function can use them; not part of the API).
  struct HeapEntry {
    double f, g;
    std::int32_t idx;
  };
  static bool worse(const HeapEntry& a, const HeapEntry& b) {  // "a is lower priority than b"
    if (a.f != b.f) return a.f > b.f;
    if (a.g != b.g) return a.g < b.g;  // prefer deeper nodes
    return a.idx > b.idx;
  }
  void reset() {
    for (std::uint32_t s : touched_) table_[s] = -1;
    touched_.clear();
    pool_.clear();
    heap_.clear();
  }
  std::size_t max_nodes_;
  std::vector<Node> pool_;
  std::vector<std::int32_t> table_;
  std::vector<std::uint32_t> touched_;
  std::size_t mask_ = 0;
  std::vector<HeapEntry> heap_;
  std::vector<Edge> edges_;
};

inline SearchResult planSpaceTime(const IEnvironment& env, int sx, int sy, int gx, int gy, SearchWorkspace& ws,
                                  const SearchOptions& opt = {}) {
  using Node = SearchWorkspace::Node;
  const auto t0 = std::chrono::steady_clock::now();
  SearchResult res;
  auto finish = [&](SearchStatus st) {
    res.status = st;
    res.nodes_used = ws.pool_.size();
    res.node_bytes = ws.pool_.size() * sizeof(Node);
    res.planning_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return res;
  };
  if (!env.cellFree(sx, sy)) return finish(SearchStatus::InvalidStart);
  if (!env.cellFree(gx, gy)) return finish(SearchStatus::InvalidGoal);

  ws.reset();
  if (opt.trace) opt.trace->clear();
  const bool timeDep = env.timeDependent();
  const bool batt = env.batteryEnabled();
  const std::uint64_t W = std::uint64_t(env.width()), H = std::uint64_t(env.height());
  auto keyOf = [&](int x, int y, int t) {
    return ((timeDep ? std::uint64_t(t) : 0u) * H + std::uint64_t(y)) * W + std::uint64_t(x);
  };
  auto hashOf = [](std::uint64_t k) {
    k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL; k ^= k >> 33;
    return k;
  };
  // Locality-preserving slot: the 8x8-cell tile (and time slot) is hashed to a 64-slot block and the cell's position
  // inside the tile picks the slot within it. A cell's 16 neighbours then mostly land in the same few cache lines
  // instead of 16 random ones. Which slot a key gets never affects the search (labels, heap order and tie-breaks do not
  // depend on it), so results are identical to a plain hash; only memory access is faster.
  const std::uint64_t Wt = (W + 7) >> 3, Ht = (H + 7) >> 3;
  auto slotOf = [&](int x, int y, int t) {
    const std::uint64_t tile = ((timeDep ? std::uint64_t(t) : 0u) * Ht + (std::uint64_t(y) >> 3)) * Wt + (std::uint64_t(x) >> 3);
    return std::size_t((hashOf(tile) << 6) | (std::uint64_t(y & 7) << 3) | std::uint64_t(x & 7)) & ws.mask_;
  };
  auto h = [&](int x, int y) { return opt.use_heuristic ? env.heuristic(x, y, gx, gy) : 0.0; };

  // Insert a label; returns node index or -1 if dominated, -2 if the node pool is full.
  auto insert = [&](int x, int y, int t, double g, double b, int parent, bool wait) -> std::int64_t {
    const std::uint64_t key = keyOf(x, y, t);
    std::size_t slot = slotOf(x, y, t);
    while (ws.table_[slot] != -1 && ws.pool_[std::size_t(ws.table_[slot])].key != key) slot = (slot + 1) & ws.mask_;
    std::int32_t head = ws.table_[slot];
    for (std::int32_t i = head; i != -1; i = ws.pool_[std::size_t(i)].next) {
      const Node& n = ws.pool_[std::size_t(i)];
      if (!n.dead && n.g <= g && n.battery >= b - opt.battery_eps) return -1;  // dominated by an existing label
    }
    if (ws.pool_.size() >= ws.max_nodes_) return -2;
    if (2 * (ws.pool_.size() + 1) > ws.table_.size()) {  // keep the load factor <= 0.5: double the table and re-slot every key
      const std::size_t cap = ws.table_.size() << 1;
      ws.table_.assign(cap, -1);
      ws.mask_ = cap - 1;
      ws.touched_.clear();
      for (std::size_t i = 0; i < ws.pool_.size(); ++i) {  // ascending: the newest label of a key ends up as the chain head
        const Node& q = ws.pool_[i];
        std::size_t s = slotOf(q.x, q.y, q.t);
        while (ws.table_[s] != -1 && ws.pool_[std::size_t(ws.table_[s])].key != q.key) s = (s + 1) & ws.mask_;
        if (ws.table_[s] == -1) ws.touched_.push_back(std::uint32_t(s));
        ws.table_[s] = std::int32_t(i);
      }
      slot = slotOf(x, y, t);
      while (ws.table_[slot] != -1 && ws.pool_[std::size_t(ws.table_[slot])].key != key) slot = (slot + 1) & ws.mask_;
      head = ws.table_[slot];
    }
    for (std::int32_t i = head; i != -1; i = ws.pool_[std::size_t(i)].next) {
      Node& n = ws.pool_[std::size_t(i)];
      if (!n.dead && g <= n.g && b >= n.battery) n.dead = 1;  // new label dominates it
    }
    if (head == -1) ws.touched_.push_back(std::uint32_t(slot));
    Node n{g, b, key, x, y, t, parent, head, 0, std::uint8_t(wait ? 1 : 0)};
    ws.pool_.push_back(n);
    const std::int32_t idx = std::int32_t(ws.pool_.size() - 1);
    ws.table_[slot] = idx;
    return idx;
  };
  auto push = [&](std::int32_t idx) {
    const Node& n = ws.pool_[std::size_t(idx)];
    ws.heap_.push_back({n.g + h(n.x, n.y), n.g, idx});
    std::push_heap(ws.heap_.begin(), ws.heap_.end(), SearchWorkspace::worse);
  };

  const std::int64_t s0 = insert(sx, sy, 0, 0.0, batt ? env.initialBattery() : 0.0, -1, false);
  if (s0 < 0) return finish(SearchStatus::NodeLimit);
  push(std::int32_t(s0));
  ++res.generated;

  while (!ws.heap_.empty()) {
    std::pop_heap(ws.heap_.begin(), ws.heap_.end(), SearchWorkspace::worse);
    const std::int32_t cur = ws.heap_.back().idx;
    ws.heap_.pop_back();
    if (ws.pool_[std::size_t(cur)].dead) continue;
    const Node curNode = ws.pool_[std::size_t(cur)];  // copy: pool_ may not reallocate (reserved) but be safe
    if (curNode.x == gx && curNode.y == gy) {
      res.cost = curNode.g;
      for (std::int32_t i = cur; i != -1; i = ws.pool_[std::size_t(i)].parent) {
        const Node& n = ws.pool_[std::size_t(i)];
        res.path.push_back({{n.x, n.y, n.t}, n.battery, n.g, n.wait != 0});
      }
      std::reverse(res.path.begin(), res.path.end());
      return finish(SearchStatus::Found);
    }
    if (opt.max_expansions && res.expanded >= opt.max_expansions) return finish(SearchStatus::ExpansionLimit);
    ++res.expanded;
    if (opt.trace) {
      SearchTrace& tr = *opt.trace;
      if (tr.x.size() >= tr.max_records) {
        tr.truncated = true;
      } else {
        if (tr.rec_of_pool.size() <= std::size_t(cur)) tr.rec_of_pool.resize(ws.pool_.size(), -1);
        tr.rec_of_pool[std::size_t(cur)] = std::int32_t(tr.x.size());
        const std::int32_t par = curNode.parent >= 0 && std::size_t(curNode.parent) < tr.rec_of_pool.size()
                                     ? tr.rec_of_pool[std::size_t(curNode.parent)] : -1;
        tr.x.push_back(curNode.x); tr.y.push_back(curNode.y); tr.parent.push_back(par);
      }
    }
    env.expand({curNode.x, curNode.y, curNode.t}, curNode.battery, ws.edges_);
    for (const Edge& e : ws.edges_) {
      ++res.generated;
      const std::int64_t r = insert(e.to.x, e.to.y, e.to.t, curNode.g + e.cost, batt ? e.battery : 0.0, cur, e.wait);
      if (r == -2) return finish(SearchStatus::NodeLimit);
      if (r >= 0) push(std::int32_t(r));
    }
  }
  return finish(SearchStatus::NoRoute);
}

}  // namespace sparrow
