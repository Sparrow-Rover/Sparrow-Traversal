#include "backend.h"
#include "report_pdf.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <QFile>
#include <QTextStream>
#include <QJsonArray>
#include <QLocale>
#include <QJsonDocument>
#include <QTimer>
#include <QtConcurrent>
#include <algorithm>
#include <cmath>
#include "sparrow_traverse/route_planner.hpp"

using namespace sparrow;

// ------------------------------------------------------------------------------------------------ route <- JSON
static QPointF pt(const QJsonValue& v, bool* ok) {
  const QJsonArray a = v.toArray();
  const bool good = a.size() == 2 && a[0].isDouble() && a[1].isDouble();
  if (ok) *ok = good;
  return good ? QPointF(a[0].toDouble(), a[1].toDouble()) : QPointF();
}

RouteView parseRoute(const QJsonObject& o, QString* err) {
  RouteView R;
  auto fail = [&](const QString& m) { if (err) *err = m; R = RouteView(); R.fatal = m; return R; };
  if (o.contains("fatal")) return fail(o["fatal"].toString());
  if (o["schema"].toString() != "sparrow-route-1") return fail("not a sparrow-route-1 plan");
  if (!o["legs"].isArray()) return fail("plan has no legs array");
  R.valid = true;
  R.ok = o["ok"].toBool();
  R.sun = o["sunlight_only"].toBool();
  R.mode = o["mode"].toString() == "safest" ? "safest" : "fastest";
  R.failedLeg = o["failed_leg"].toInt(-1);
  R.dist = o["distance_m"].toDouble(); R.time = o["time_s"].toDouble();
  R.endWh = o["battery_end_wh"].toDouble(); R.minWh = o["battery_min_wh"].toDouble();
  R.floorWh = o["battery_floor_wh"].toDouble(); R.capWh = o["battery_capacity_wh"].toDouble();
  R.planMs = o["planning_ms"].toDouble();
  double d0 = 0, t0 = 0;
  const QJsonArray legs = o["legs"].toArray();
  int idx = 0;
  for (const QJsonValue& lv : legs) {
    const QJsonObject lo = lv.toObject();
    LegView L;
    bool a, b;
    pt(lo["from"], &a); pt(lo["to"], &b);
    if (!a || !b) return fail("a plan leg has a malformed from/to");
    L.ok = lo["ok"].toBool(); L.reject = lo["reject"].toString(); L.message = lo["message"].toString();
    L.planMs = lo["planning_ms"].toDouble(); L.expanded = qint64(lo["expanded"].toDouble()); L.curvViolations = lo["curvature_violations"].toInt();
    for (const QJsonValue& pv : lo["path"].toArray()) {
      bool g; const QPointF p = pt(pv, &g);
      if (!g) return fail("a plan path point is malformed");
      L.path.push_back(p);
    }
    const QJsonObject st = lo["stats"].toObject(), pr = lo["profile"].toObject();
    L.dist = st["distance_m"].toDouble(); L.time = st["time_s"].toDouble(); L.maxSlope = st["max_slope_deg"].toDouble();
    L.batStart = st["battery_start_wh"].toDouble(); L.batEnd = st["battery_end_wh"].toDouble(); L.batMin = st["battery_min_wh"].toDouble();
    if (L.ok) {
      const QJsonArray D = pr["dist_m"].toArray(), T = pr["time_s"].toArray(), Z = pr["z_m"].toArray(), S = pr["slope_deg"].toArray(), B = pr["battery_wh"].toArray();
      const int n = D.size();
      if (n != T.size() || n != Z.size() || n != S.size() || n != B.size()) return fail("profile arrays differ in length");
      // cumulative polyline distance, to place profile samples on the path
      QVector<double> cum(L.path.size(), 0.0);
      for (int k = 1; k < L.path.size(); ++k) cum[k] = cum[k - 1] + std::hypot(L.path[k].x() - L.path[k - 1].x(), L.path[k].y() - L.path[k - 1].y());
      int j = 0;
      for (int k = 0; k < n && L.path.size() >= 2; ++k) {
        const double dk = D[k].toDouble();
        while (j < cum.size() - 2 && cum[j + 1] < dk) ++j;
        const double seg = std::max(1e-9, cum[j + 1] - cum[j]), f = std::min(1.0, std::max(0.0, (dk - cum[j]) / seg));
        const QPointF p = L.path[j] + (L.path[j + 1] - L.path[j]) * f;
        R.samples.push_back({d0 + dk, t0 + T[k].toDouble(), Z[k].toDouble(), B[k].toDouble(), S[k].toDouble(), p.x(), p.y(), idx});
      }
      d0 += L.dist; t0 += L.time;
      R.boundsD.push_back(d0); R.boundsT.push_back(t0);
    }
    R.legs.push_back(std::move(L));
    ++idx;
  }
  // energy drawn so far and power draw (central difference over +-4 samples smooths the profile's quantisation)
  const int ns = R.samples.size();
  for (int i = 0; i < ns; ++i) {
    Sample& s = R.samples[i];
    s.used = std::max(0.0, R.samples.first().wh - s.wh);
    const int a = std::max(0, i - 4), b = std::min(ns - 1, i + 4);
    const double dt = R.samples[b].t - R.samples[a].t;
    s.pw = dt > 1e-9 ? std::max(0.0, (R.samples[a].wh - R.samples[b].wh) * 3600.0 / dt) : 0.0;
  }
  return R;
}

// ------------------------------------------------------------------------------------------------ planning worker
#if defined(__APPLE__)
#include <sys/sysctl.h>
#else
#include <unistd.h>
#endif
std::size_t autoNodeCeiling() {
  std::uint64_t ram = 0;
#if defined(__APPLE__)
  std::uint64_t v = 0; std::size_t len = sizeof(v);
  if (sysctlbyname("hw.memsize", &v, &len, nullptr, 0) == 0) ram = v;
#else
  const long pages = sysconf(_SC_PHYS_PAGES), ps = sysconf(_SC_PAGE_SIZE);
  if (pages > 0 && ps > 0) ram = std::uint64_t(pages) * std::uint64_t(ps);
#endif
  if (ram == 0) ram = std::uint64_t(8) << 30;  // unknown: assume 8 GB
  const std::uint64_t labels = ram / 2 / 64;
  return std::size_t(std::min<std::uint64_t>(labels, 0x7ffffff0u));  // node indices are int32
}

PlanOutput Backend::runPlan(const TerrainSource* t, const QJsonObject& q, bool recordTrace) {
  PlanOutput out;
  auto fatal = [&](const QString& m) {
    out.json = QJsonDocument(QJsonObject{{"schema", "sparrow-route-1"}, {"ok", false}, {"fatal", m}}).toJson(QJsonDocument::Compact);
    return out;
  };
  bool ok;
  RouteRequest rq;
  const QPointF s = pt(q["start"], &ok);
  if (!ok) return fatal("missing rover position");
  rq.start = {s.x(), s.y()};
  double minx = s.x(), maxx = s.x(), miny = s.y(), maxy = s.y();
  for (const QJsonValue& v : q["waypoints"].toArray()) {
    const QPointF p = pt(v, &ok);
    if (!ok) return fatal("malformed waypoint");
    rq.waypoints.push_back({p.x(), p.y()});
    minx = std::min(minx, p.x()); maxx = std::max(maxx, p.x()); miny = std::min(miny, p.y()); maxy = std::max(maxy, p.y());
  }
  if (rq.waypoints.empty()) return fatal("no waypoints");
  rq.mode = q["mode"].toString() == "safest" ? Mode::Safest : Mode::Fastest;
  rq.sunlight_only = q["sunlight"].toBool();
  rq.battery_wh = q["battery_wh"].toDouble(-1.0);
  rq.record_trace = recordTrace;

  // Planning window: bounding box of the route plus a margin, clipped to the map. The planner holds its grid in RAM, so
  // a multi-GB map is planned through a window, never loaded whole. If the window has more cells than the planner
  // cap, it is block-averaged by an integer factor (coarser planning cell) so a route of any length still fits.
  const double span = std::max(maxx - minx, maxy - miny), margin = std::max(200.0, 0.3 * span);
  const double c = t->cell();
  const int x0 = std::max(0, int(std::floor((minx - margin - t->originX()) / c))), x1 = std::min(t->w(), int(std::ceil((maxx + margin - t->originX()) / c)) + 1);
  const int y0 = std::max(0, int(std::floor((miny - margin - t->originY()) / c))), y1 = std::min(t->h(), int(std::ceil((maxy + margin - t->originY()) / c)) + 1);
  if (x1 - x0 < 2 || y1 - y0 < 2) return fatal("planning window is outside the map");
  const long long kMaxCells = q["max_window_cells"].toInteger(4096LL * 4096LL);  // TBD - placeholder planning-window cap (16.7M cells ~ 0.5 GB of planner arrays)
  constexpr int kMaxDecimation = 1024;  // any route on any map: the planning cell just gets coarser
  int f = 1;
  while (((long long)(x1 - x0) / f) * ((long long)(y1 - y0) / f) > kMaxCells && f < kMaxDecimation) f *= 2;
  if (((long long)(x1 - x0) / f) * ((long long)(y1 - y0) / f) > kMaxCells)
    return fatal("route spans too much terrain even at the coarsest planning resolution. Add intermediate waypoints.");
  HeightGrid g;
  std::vector<std::uint8_t> nodata;
  if (!t->cropDecimated(x0, y0, x1, y1, f, g, &nodata)) return fatal("planning window is outside the map");
  out.planCellM = g.cell;
  out.decimation = f;

  PlannerSettings set;
  set.fastest.battery.enabled = true;  // battery floor is a HARD constraint in the app
  set.safest.battery.enabled = true;
  // The core default (2M labels) is a TBD placeholder for the rover's memory. This laptop app can afford more: sunlight
  // searches (time dimension) and long legs need several million labels. 8M labels ~ 0.5 GB, TBD placeholder.
  {
    // The search workspace now grows on demand, so this is only a ceiling. Default: whatever half of the machine's RAM can
    // hold (~64 bytes per label incl. the hash table), so a search is never stopped while the machine can still do it.
    // A positive "max_nodes_m" (millions) in the request overrides it.
    std::size_t ceiling = autoNodeCeiling();
    const double m = q["max_nodes_m"].toDouble(0.0);
    if (m > 0) ceiling = std::size_t(m * 1e6);
    set.fastest.search.max_nodes = set.safest.search.max_nodes = std::max<std::size_t>(ceiling, 1u << 20);
  }
  TraverseConfig& cfg = rq.mode == Mode::Safest ? set.safest : set.fastest;
  const double climb = q["climb_deg"].toDouble(-1), cross = q["cross_deg"].toDouble(-1);
  if (climb >= 1 && cross >= 1) { cfg.slope.climb_deg = climb; cfg.slope.cross_deg = cross; }  // 25 vs 30 deg stays a parameter
  set.sun_slot_offset = q["sun_offset"].toInt(0);
  const double ox = g.origin_x, oy = g.origin_y;
  const bool wantOrder = q["order"].toString() == "optimize" && rq.waypoints.size() >= 2 && rq.waypoints.size() <= 9;
  HeightGrid gForPairs;
  if (wantOrder) gForPairs = g;  // the pair searches run on their own planners (one per thread)
  TraversePlanner tp(std::move(g), set);
  tp.setBatteryEps(0.05);
  tp.setKeepoutMask(nodata);  // no-data cells are keep-out; they can never be driven over
  for (const QJsonValue& kv : q["keepout"].toArray()) {
    const QJsonArray k = kv.toArray();
    if (k.size() == 4) tp.addKeepoutRect(k[0].toDouble(), k[1].toDouble(), k[2].toDouble(), k[3].toDouble());
  }
  RoutePlanner rp(tp);
  // Optional: choose the visiting order. Exact (Held-Karp) over directed leg times from real planner runs between every
  // pair of points, open path from the rover, free end. Waypoint counts above kMaxOrderWps keep the given order.
  const int nw = int(rq.waypoints.size());
  constexpr int kMaxOrderWps = 9;  // TBD placeholder: 9 waypoints = 81 pair plans
  const RouteRequest placedRq = rq;  // the order as placed, kept for the comparison plan
  if (q["order"].toString() == "optimize" && nw >= 2 && nw <= kMaxOrderWps) {
    const auto tOrder = std::chrono::steady_clock::now();
    std::vector<Vec2> P{rq.start};
    for (const Vec2& w : rq.waypoints) P.push_back(w);
    const double INF = 1e18;
    std::vector<std::vector<double>> C(std::size_t(nw + 1), std::vector<double>(std::size_t(nw + 1), INF));
    // The n*(n-1)+n pair plans are independent: run them on several threads, each with its own planner (own workspace).
    // Each pair is planned exactly as it would be alone, so the costs (and therefore the chosen order) do not depend on
    // the thread count.
    std::vector<std::pair<int, int>> pairs;
    for (int i = 0; i <= nw; ++i)
      for (int j = 1; j <= nw; ++j) if (i != j) pairs.push_back({i, j});
    std::atomic<std::size_t> nextPair{0};
    auto worker = [&] {
      PlannerSettings ps = set;
      ps.fastest.search.max_nodes = ps.safest.search.max_nodes = std::size_t(1) << 21;  // smaller workspace per thread
      HeightGrid gc = gForPairs;
      TraversePlanner ptp(std::move(gc), ps);
      ptp.setBatteryEps(0.05);
      ptp.setKeepoutMask(nodata);
      for (const QJsonValue& kv : q["keepout"].toArray()) {
        const QJsonArray k = kv.toArray();
        if (k.size() == 4) ptp.addKeepoutRect(k[0].toDouble(), k[1].toDouble(), k[2].toDouble(), k[3].toDouble());
      }
      RoutePlanner prp(ptp);
      for (std::size_t n; (n = nextPair.fetch_add(1)) < pairs.size();) {
        const int i = pairs[n].first, j = pairs[n].second;
        RouteRequest pr; pr.start = P[std::size_t(i)]; pr.waypoints = {P[std::size_t(j)]}; pr.mode = rq.mode; pr.sunlight_only = rq.sunlight_only; pr.battery_wh = rq.battery_wh;
        const RouteResult pq = prp.plan(pr);
        if (pq.ok()) C[std::size_t(i)][std::size_t(j)] = pq.time_s;  // distinct (i,j) per pair: no two threads write one cell
      }
    };
    const unsigned envTh = unsigned(qEnvironmentVariableIntValue("SPARROW_PAIR_THREADS"));  // 0 = automatic; 1 forces serial (for timing)
    const unsigned nth = envTh ? envTh : std::max(1u, std::min(8u, std::min(std::thread::hardware_concurrency(), unsigned(pairs.size()))));
    std::vector<std::thread> pool;
    for (unsigned k = 1; k < nth; ++k) pool.emplace_back(worker);
    worker();
    for (std::thread& th : pool) th.join();
    const int full = (1 << nw);
    std::vector<double> dp(std::size_t(full) * std::size_t(nw), INF);
    std::vector<int> par(dp.size(), -1);
    for (int j = 0; j < nw; ++j) dp[std::size_t(1 << j) * std::size_t(nw) + std::size_t(j)] = C[0][std::size_t(j + 1)];
    for (int m = 1; m < full; ++m)
      for (int j = 0; j < nw; ++j) {
        const double cur = dp[std::size_t(m) * std::size_t(nw) + std::size_t(j)];
        if (!(m & (1 << j)) || cur >= INF) continue;
        for (int k = 0; k < nw; ++k) {
          if (m & (1 << k)) continue;
          const double nv = cur + C[std::size_t(j + 1)][std::size_t(k + 1)];
          double& d = dp[std::size_t(m | (1 << k)) * std::size_t(nw) + std::size_t(k)];
          if (nv < d) { d = nv; par[std::size_t(m | (1 << k)) * std::size_t(nw) + std::size_t(k)] = j; }
        }
      }
    int bj = -1; double best = INF;
    for (int j = 0; j < nw; ++j) { const double v = dp[std::size_t(full - 1) * std::size_t(nw) + std::size_t(j)]; if (v < best) { best = v; bj = j; } }
    if (bj >= 0) {  // every waypoint reachable in some order; otherwise keep the given order and let the plan report why
      std::vector<int> ord; int m = full - 1, j = bj;
      while (j >= 0) { ord.push_back(j); const int pj = par[std::size_t(m) * std::size_t(nw) + std::size_t(j)]; m &= ~(1 << j); j = pj; }
      std::reverse(ord.begin(), ord.end());
      std::vector<Vec2> nwp;
      for (int idx : ord) nwp.push_back(rq.waypoints[std::size_t(idx)]);
      rq.waypoints = nwp; out.order = ord;
    }
    out.orderMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tOrder).count();
  }
  const RouteResult R = rp.plan(rq);
  out.json = QByteArray::fromStdString(toJson(R, rq.mode, rq.sunlight_only));
  {  // comparison: the same route in the order the user placed the points (only when the optimiser actually changed it)
    bool changedOrder = false;
    for (std::size_t i = 0; i < out.order.size(); ++i) changedOrder = changedOrder || out.order[i] != int(i);
    if (changedOrder) {
      RouteRequest ar = placedRq; ar.record_trace = false;
      out.altJson = QByteArray::fromStdString(toJson(rp.plan(ar), ar.mode, ar.sunlight_only));
    } else out.order.clear();  // already in the fastest order: nothing to show
  }
  if (recordTrace)
    for (const RouteLeg& L : R.legs) {
      TraceLeg tl;
      tl.cell = tp.grid().cell;
      tl.truncated = L.trace.truncated;
      tl.expanded = qint64(L.resp.expanded);
      const int n = int(L.trace.size());
      tl.x.resize(n); tl.y.resize(n); tl.parent.resize(n);
      for (int i = 0; i < n; ++i) {
        tl.x[i] = float(ox + L.trace.x[std::size_t(i)] * tl.cell);
        tl.y[i] = float(oy + L.trace.y[std::size_t(i)] * tl.cell);
        tl.parent[i] = L.trace.parent[std::size_t(i)];
      }
      out.traces.push_back(std::move(tl));
    }
  return out;
}

// ------------------------------------------------------------------------------------------------ Backend
Backend::Backend(QObject* parent)
    : QObject(parent), terrain_(std::make_unique<TerrainSource>()), link_(std::make_unique<StandaloneLink>()),
      debounce_(new QTimer(this)), watcher_(new QFutureWatcher<PlanOutput>(this)), playTimer_(new QTimer(this)) {
  debounce_->setSingleShot(true);
  debounce_->setInterval(350);
  connect(debounce_, &QTimer::timeout, this, &Backend::startPlan);
  playTimer_->setInterval(16);
  connect(playTimer_, &QTimer::timeout, this, [this] {
    const double total = playTotal();
    // ~6 s for the whole search at 1x, whatever its size
    playPos_ = std::min(total, playPos_ + total * (0.016 / 6.0) * playSpeed_);
    if (playPos_ >= total) { playing_ = false; playTimer_->stop(); }
    emit playbackChanged(); emit viewNeedsRedraw();
  });
  connect(watcher_, &QFutureWatcher<PlanOutput>::finished, this, [this] {
    const PlanOutput out = watcher_->result();
    if (pending_) { pending_ = false; startPlan(); return; }  // inputs changed while planning: this answer is stale
    QString err;
    RouteView rv = parseRoute(QJsonDocument::fromJson(out.json).object(), &err);
    rv.traces = out.traces; rv.planCellM = out.planCellM;
    if (rv.valid) lastJson_ = out.json;
    if (!rv.valid) {
      route_ = RouteView(); emit routeChanged(); emit viewNeedsRedraw();
      setPlanState("error", "bad"); emit toast("Plan failed: " + err, true);
      return;
    }
    // Waypoint numbers never change. The optimiser only decides which waypoint each leg goes to.
    visitOrder_.clear(); altRoute_ = RouteView(); orderApplied_ = false;
    if (!out.order.empty() && out.order.size() == std::size_t(wps_.size())) {
      for (int w : out.order) visitOrder_.push_back(w);
      orderApplied_ = true;
      if (!out.altJson.isEmpty()) { QString e2; altRoute_ = parseRoute(QJsonDocument::fromJson(out.altJson).object(), &e2); }
    }
    applyResult(rv);
    setPlanState(rv.ok ? QString("planned in %1 ms").arg(rv.planMs, 0, 'f', 0) : QString("REJECTED"), rv.ok ? "ok" : "bad");
    if (searchVisible_ && hasTrace()) { playPos_ = 0; playing_ = true; playTimer_->start(); emit playbackChanged(); }
  });
}

Backend::~Backend() {
  cancelOverview_ = true;
  if (overviewThread_.joinable()) overviewThread_.join();
  watcher_->waitForFinished();
}

bool Backend::openTerrain(const QString& path, QString* err) {
  if (!terrain_->open(path, err)) return false;
  {  // shaded-relief image next to the grid (<name>.spgrid -> <name>_hillshade.spimg), if there is one
    QString base = path; if (base.endsWith(".spgrid")) base.chop(7);
    const QString img = base + "_hillshade.spimg";
    QString ie;
    if (QFile::exists(img) && !terrain_->openImage(img, &ie)) qWarning("hillshade image ignored: %s", qPrintable(ie));
  }
  // Sensible start so Plan works at once: the rover at the map centre, or the nearest cell with data if that is blank.
  const double cx = terrain_->originX() + 0.5 * (terrain_->w() - 1) * terrain_->cell(), cy = terrain_->originY() + 0.5 * (terrain_->h() - 1) * terrain_->cell();
  for (int r = 0; r < 400 && !hasRover_; ++r)
    for (int k = 0; k < 8 && !hasRover_; ++k) {
      const double a = k * 0.785398, d = r * 25 * terrain_->cell();
      const double x = cx + d * std::cos(a), y = cy + d * std::sin(a);
      if (terrain_->hasData(x, y)) { rover_ = {x, y}; hasRover_ = true; }
    }
  emit terrainChanged(); emit waypointsChanged();
  return true;
}

void Backend::startOverviews() {
  if (overviewThread_.joinable() || !terrain_->isOpen()) return;
  overviewThread_ = std::thread([this] {
    terrain_->buildOverviews([this](double p) {
      progress_ = p;
      QMetaObject::invokeMethod(this, [this] { emit terrainChanged(); }, Qt::QueuedConnection);
    }, &cancelOverview_);
    progress_ = 1.0;
    QMetaObject::invokeMethod(this, [this] { emit terrainChanged(); emit viewNeedsRedraw(); }, Qt::QueuedConnection);
  });
}

void Backend::setLink(std::unique_ptr<IRoverLink> l) { link_ = std::move(l); emit linkChanged(); }
QString Backend::linkText() const { return link_->connected() ? link_->name() : link_->name() + " - no rover link"; }

QString Backend::terrainInfo() const {
  if (!terrain_->isOpen()) return "no map";
  return QString("%1 x %2 cells, %3 m/cell (%4 x %5 km)%6").arg(terrain_->w()).arg(terrain_->h()).arg(terrain_->cell())
      .arg(terrain_->widthM() / 1000, 0, 'f', 2).arg(terrain_->heightM() / 1000, 0, 'f', 2)
      .arg(terrain_->overviewsReady() ? "" : QString("  (building overview %1%)").arg(int(progress_.load() * 100)));
}

void Backend::setPlanState(const QString& s, const QString& kind) { planState_ = s; planKind_ = kind; emit planStateChanged(); }

void Backend::setMode(const QString& m) {
  const QString n = m == "safest" ? "safest" : "fastest";
  if (n == mode_) return;
  mode_ = n;
  if (!climbTouched_) climbDeg_ = n == "safest" ? 16.0 : 25.0;
  emit settingsChanged(); changed();
}
void Backend::setSunlight(bool v) { if (v == sunlight_) return; sunlight_ = v; emit settingsChanged(); changed(); }
void Backend::setBatteryWh(double v) { v = std::min(330.0, std::max(0.0, v)); if (v == batteryWh_) return; batteryWh_ = v; emit settingsChanged(); changed(); }
void Backend::setClimbDeg(double v) { v = std::min(45.0, std::max(1.0, v)); if (v == climbDeg_) return; climbTouched_ = true; climbDeg_ = v; emit settingsChanged(); changed(); }
void Backend::setSunOffset(int v) { v = std::min(359, std::max(0, v)); if (v == sunOffset_) return; sunOffset_ = v; emit settingsChanged(); changed(); }
void Backend::setOrderMode(const QString& m) {
  const QString n = m == "fastest" ? "fastest" : "given";
  if (n == orderMode_) return;
  orderMode_ = n; emit settingsChanged(); changed();
}
void Backend::setAutoPlan(bool v) { autoPlan_ = v; emit settingsChanged(); if (v) changed(); }
void Backend::setShowSteep(bool v) { showSteep_ = v; emit settingsChanged(); emit viewNeedsRedraw(); }
void Backend::setTool(const QString& t) { if (t == tool_) return; tool_ = t; emit toolChanged(); }

void Backend::changed() {
  orderApplied_ = false;  // a fresh edit invalidates the last order comparison
  emit waypointsChanged(); emit viewNeedsRedraw();
  if (!autoPlan_) { setPlanState("changed - press Plan now", "warn"); return; }
  if (watcher_->isRunning()) pending_ = true;
  debounce_->start();
}

void Backend::addWaypoint(double x, double y) {
  if (!terrain_->contains(x, y)) { emit toast("That point is outside the map.", true); return; }
  if (!terrain_->hasData(x, y)) { emit toast("No elevation data there (blank area of the map). Pick a point on the terrain.", true); return; }
  wps_.push_back({x, y}); changed();
}
void Backend::moveWaypoint(int i, double x, double y) {
  if (i < 0 || i >= wps_.size() || !terrain_->hasData(x, y)) return;
  wps_[i] = {x, y}; emit waypointsChanged(); emit viewNeedsRedraw();
}
void Backend::commitMove() { changed(); }
void Backend::removeWaypoint(int i) { if (i < 0 || i >= wps_.size()) return; wps_.remove(i); visitOrder_.clear(); altRoute_ = RouteView(); changed(); }
void Backend::clearWaypoints() { wps_.clear(); visitOrder_.clear(); altRoute_ = RouteView(); orderApplied_ = false; route_ = RouteView(); emit routeChanged(); changed(); }
void Backend::setRover(double x, double y) {
  if (!terrain_->contains(x, y)) { emit toast("That point is outside the map.", true); return; }
  if (!terrain_->hasData(x, y)) { emit toast("No elevation data there (blank area of the map). Pick a point on the terrain.", true); return; }
  rover_ = {x, y}; hasRover_ = true; changed();
}
void Backend::addKeepout(double x0, double y0, double x1, double y1) { keeps_.push_back({x0, y0, x1, y1}); changed(); }
void Backend::clearKeepouts() { keeps_.clear(); changed(); }
void Backend::setHoverSample(int i) { hover_ = i; emit viewNeedsRedraw(); }

QByteArray Backend::buildRequest(bool& ok, QString& err) const {
  ok = false;
  if (!hasRover_) { err = "set the rover position first"; return {}; }
  if (wps_.isEmpty()) { err = "add at least one waypoint"; return {}; }
  QJsonArray wp, ko;
  for (const QPointF& p : wps_) wp.push_back(QJsonArray{p.x(), p.y()});
  for (const auto& k : keeps_) ko.push_back(QJsonArray{k[0], k[1], k[2], k[3]});
  const double crossDef = mode_ == "safest" ? 12.0 : 25.0;
  QJsonObject q{{"order", orderMode_ == "fastest" ? "optimize" : "given"}, {"start", QJsonArray{rover_.x(), rover_.y()}}, {"waypoints", wp}, {"mode", mode_}, {"sunlight", sunlight_},
                {"sun_offset", sunOffset_}, {"battery_wh", batteryWh_}, {"keepout", ko}, {"max_nodes_m", nodeLimitM_}, {"max_window_cells", qint64(windowCells_)}, {"climb_deg", climbDeg_},
                {"cross_deg", std::min(crossDef, climbDeg_)}};
  ok = true;
  return QJsonDocument(q).toJson(QJsonDocument::Compact);
}

// User pressed "Plan now": always say what happened, never fail silently.
void Backend::planNow() {
  if (!hasRover_) { emit toast("Place the rover first: choose the Rover tool and click the map.", true); return; }
  if (wps_.isEmpty()) { emit toast("Add at least one waypoint: choose the Waypoints tool and click the map.", true); return; }
  startPlan();
}

void Backend::startPlan() {
  debounce_->stop();
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  if (!ok) { route_ = RouteView(); emit routeChanged(); emit viewNeedsRedraw(); setPlanState("idle", "idle"); return; }
  if (watcher_->isRunning()) { pending_ = true; return; }
  playTimer_->stop(); playing_ = false;
  setPlanState("planning...", "warn");
  const QJsonObject q = QJsonDocument::fromJson(req).object();
  const TerrainSource* t = terrain_.get();
  watcher_->setFuture(QtConcurrent::run([t, q] { return Backend::runPlan(t, q); }));
}

RouteView Backend::planBlocking() {
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  if (!ok) { RouteView r; r.fatal = err; return r; }
  const PlanOutput out = runPlan(terrain_.get(), QJsonDocument::fromJson(req).object());
  RouteView rv = parseRoute(QJsonDocument::fromJson(out.json).object(), &err);
  rv.traces = out.traces; rv.planCellM = out.planCellM;
  if (rv.valid) { lastJson_ = out.json; applyResult(rv); playPos_ = playTotal(); playing_ = false; }
  return rv;
}

void Backend::applyResult(const RouteView& rv) {
  route_ = rv; hover_ = -1; ++serial_;
  emit routeChanged(); emit waypointsChanged(); emit viewNeedsRedraw();
}

void Backend::requestStop() {
  const StopResult r = link_->requestStop();
  emit toast(r.sent ? "Stop requested. Confirm the rover has actually stopped."
                    : "NOT SENT: " + r.reason + ". This button is a software REQUEST; the hardware E-stop is the real stop.", !r.sent);
}

// ------------------------------------------------------------------------------------------------ export / import
bool Backend::exportCsv(const QString& path) {
  if (!route_.valid || route_.samples.isEmpty()) { emit toast("Nothing to export yet.", true); return false; }
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) { emit toast("Cannot write " + path + ": " + f.errorString(), true); return false; }
  const RouteView& R = route_;
  QTextStream o(&f);
  o << "# Sparrow ground control route export. Battery, power and time are PLACEHOLDER MODEL ESTIMATES, not measurements.\n";
  o << "# mode," << R.mode << ",sunlight_only," << (R.sun ? "yes" : "no") << ",route_ok," << (R.ok ? "yes" : "no") << "\n";
  o << "# total_distance_m," << QString::number(R.dist, 'f', 1) << ",total_time_s," << QString::number(R.time, 'f', 1) << ",battery_end_wh,"
    << QString::number(R.endWh, 'f', 2) << ",battery_min_wh," << QString::number(R.minWh, 'f', 2) << ",battery_floor_wh," << QString::number(R.floorWh, 'f', 2) << "\n";
  o << "# planning_ms," << QString::number(R.planMs, 'f', 0) << ",planning_cell_m," << QString::number(R.planCellM, 'f', 1) << ",coordinates,local map frame metres (x east, y north)\n";
  o << "# leg,ok,distance_m,time_s,max_slope_deg,battery_start_wh,battery_end_wh,nodes_expanded\n";
  for (int i = 0; i < R.legs.size(); ++i) {
    const LegView& L = R.legs[i];
    o << "# " << i + 1 << "," << (L.ok ? "yes" : "no") << "," << QString::number(L.dist, 'f', 1) << "," << QString::number(L.time, 'f', 1) << ","
      << QString::number(L.maxSlope, 'f', 1) << "," << QString::number(L.batStart, 'f', 1) << "," << QString::number(L.batEnd, 'f', 1) << "," << L.expanded << "\n";
  }
  o << "leg,to_waypoint,x_m,y_m,distance_m,time_s,elevation_m,slope_deg,battery_wh,energy_used_wh,power_w\n";
  for (const Sample& s : R.samples)
    o << s.leg + 1 << "," << waypointOfLeg(s.leg) + 1 << "," << QString::number(s.x, 'f', 2) << "," << QString::number(s.y, 'f', 2) << "," << QString::number(s.d, 'f', 2) << ","
      << QString::number(s.t, 'f', 2) << "," << QString::number(s.z, 'f', 2) << "," << QString::number(s.slope, 'f', 2) << ","
      << QString::number(s.wh, 'f', 3) << "," << QString::number(s.used, 'f', 3) << "," << QString::number(s.pw, 'f', 1) << "\n";
  emit toast("Exported " + path, false);
  return true;
}

bool Backend::exportPlan(const QString& path) {
  if (path.endsWith(".pdf", Qt::CaseInsensitive)) {
    QString e;
    if (!writeReportPdf(path, *this, &e)) { emit toast("PDF export failed: " + e, true); return false; }
    emit toast("Exported " + path, false);
    return true;
  }
  if (path.endsWith(".csv", Qt::CaseInsensitive)) return exportCsv(path);
  if (!route_.valid) { emit toast("Nothing to export yet.", true); return false; }
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  if (lastJson_.isEmpty()) { emit toast("Export failed: no plan on screen", true); return false; }
  QJsonObject o = QJsonDocument::fromJson(lastJson_).object();  // exactly what is on screen
  if (ok) o["request"] = QJsonDocument::fromJson(req).object();
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly)) { emit toast("Cannot write " + path + ": " + f.errorString(), true); return false; }
  f.write(QJsonDocument(o).toJson(QJsonDocument::Compact));
  emit toast("Exported " + path, false);
  return true;
}

bool Backend::importPlan(const QString& path) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) { emit toast("Cannot read " + path, true); return false; }
  if (f.size() > 50'000'000) { emit toast("Import failed: file too large", true); return false; }
  QJsonParseError pe;
  const QByteArray raw = f.readAll();
  const QJsonDocument d = QJsonDocument::fromJson(raw, &pe);
  if (d.isNull() || !d.isObject()) { emit toast("Import failed: " + pe.errorString(), true); return false; }
  QString err;
  const RouteView rv = parseRoute(d.object(), &err);
  if (!rv.valid || rv.legs.isEmpty()) { emit toast("Import failed: " + (err.isEmpty() ? QString("no legs") : err), true); return false; }
  const QJsonArray legs = d.object()["legs"].toArray();
  bool a, b;
  const QPointF from = pt(legs[0].toObject()["from"], &a);
  QVector<QPointF> w;
  for (const QJsonValue& l : legs) { w.push_back(pt(l.toObject()["to"], &b)); if (!b) { emit toast("Import failed: malformed waypoint", true); return false; } }
  for (const QPointF& p : w) if (!terrain_->contains(p.x(), p.y())) { emit toast("Import failed: a waypoint is outside the loaded map", true); return false; }
  rover_ = from; hasRover_ = true; wps_ = w; visitOrder_.clear(); altRoute_ = RouteView(); orderApplied_ = false; mode_ = rv.mode; sunlight_ = rv.sun;
  lastJson_ = raw;
  applyResult(rv);
  playing_ = false; playTimer_->stop(); playPos_ = 0; emit playbackChanged();
  emit settingsChanged();
  setPlanState("imported (not re-planned)", "warn");
  emit toast("Imported " + path, false);
  return true;
}

// ------------------------------------------------------------------------------------------------ view helpers
QString Backend::fmtDist(double m) const { return m >= 1000 ? QString::number(m / 1000, 'f', 2) + " km" : QString::number(std::lround(m)) + " m"; }
QString Backend::fmtTime(double s) const {
  const long long t = std::llround(s), h = t / 3600, m = (t % 3600) / 60, r = t % 60;
  if (h) return QString("%1h %2m").arg(h).arg(m, 2, 10, QChar('0'));
  if (m) return QString("%1m %2s").arg(m).arg(r, 2, 10, QChar('0'));
  return QString("%1s").arg(r);
}
QString Backend::roverText() const { return hasRover_ ? QString("%1, %2 m").arg(rover_.x(), 0, 'f', 0).arg(rover_.y(), 0, 'f', 0) : "pick with the Rover tool"; }

QVariantList Backend::waypoints() const {
  QVariantList l;
  for (int i = 0; i < wps_.size(); ++i)
    l.push_back(QVariantMap{{"x", wps_[i].x()}, {"y", wps_[i].y()}, {"failed", waypointFailed(i)}, {"legIndex", legOfWaypoint(i)}, {"text", QString("%1, %2 m").arg(wps_[i].x(), 0, 'f', 0).arg(wps_[i].y(), 0, 'f', 0)}});
  return l;
}

qint64 Backend::expandedTotal() const { qint64 n = 0; for (const LegView& L : route_.legs) n += L.expanded; return n; }

QVariantMap Backend::summary() const {
  const RouteView& R = route_;
  if (!R.valid) return {};
  bool anyOk = false;
  for (const LegView& L : R.legs) anyOk = anyOk || L.ok;
  if (!anyOk)  // nothing was planned: show dashes, not misleading zeros
    return {{"ok", false}, {"distance", QString::fromUtf8("\u2014")}, {"time", QString::fromUtf8("\u2014")}, {"endWh", QString::fromUtf8("\u2014")},
            {"minWh", QString::fromUtf8("\u2014")}, {"low", false}, {"nearFloor", false}, {"mode", R.mode + (R.sun ? " + sunlight" : "")},
            {"planMs", QString::number(R.planMs, 'f', 0) + " ms"}, {"expanded", QLocale().toString(expandedTotal())}, {"cell", QString()}};
  return {{"ok", R.ok}, {"distance", fmtDist(R.dist)}, {"time", fmtTime(R.time)}, {"endWh", QString::number(R.endWh, 'f', 1) + " Wh"},
          {"minWh", QString::number(R.minWh, 'f', 1) + " Wh"}, {"low", R.minWh < R.floorWh}, {"mode", R.mode + (R.sun ? " + sunlight" : "")},
          {"planMs", QString::number(R.planMs, 'f', 0) + " ms"}, {"nearFloor", R.minWh < R.floorWh + 20},
          {"expanded", QLocale().toString(expandedTotal())}, {"cell", R.planCellM > 6.0 ? QString::number(R.planCellM, 'f', 0) + " m" : QString()}};
}
// "Fastest order" explanation: waypoint numbers stay as placed; this says in which order they are visited, what that route
// costs, and what the as-placed order would have cost (both fully planned, so the comparison is real, not an estimate).
QVariantMap Backend::orderInfo() const {
  if (!orderApplied_ || !route_.valid || visitOrder_.size() != wps_.size()) return {{"visible", false}};
  auto seq = [](const QVector<int>& o) { QStringList s; for (int w : o) s << QString::number(w + 1); return s.join("  \u2192  "); };
  QVector<int> placed; for (int k = 0; k < wps_.size(); ++k) placed.push_back(k);
  QVariantMap m{{"visible", true}, {"fastestSeq", seq(visitOrder_)}, {"placedSeq", seq(placed)}};
  m["fastest"] = route_.ok ? fmtDist(route_.dist) + "  \u00b7  " + fmtTime(route_.time) : QString("cannot be fully planned");
  const bool altOk = altRoute_.valid && altRoute_.ok;
  m["placed"] = altOk ? fmtDist(altRoute_.dist) + "  \u00b7  " + fmtTime(altRoute_.time) : QString("cannot be fully planned");
  if (route_.ok && altOk) {
    const double d = altRoute_.time - route_.time;
    m["saving"] = d > 1.0 ? "Visiting in this order saves " + fmtTime(d) + " and " + fmtDist(std::max(0.0, altRoute_.dist - route_.dist)) + " of driving."
                          : QString("Both orders take about the same time.");
  } else if (route_.ok) {
    m["saving"] = "The order you placed them in cannot be fully planned (a leg is unreachable or over the battery limit); this order can.";
  } else {
    m["saving"] = "";
  }
  m["hasAlt"] = altOk;
  return m;
}

QVariantList Backend::legs() const {
  QVariantList l;
  for (int i = 0; i < route_.legs.size(); ++i) {
    const LegView& L = route_.legs[i];
    l.push_back(QVariantMap{{"index", i + 1}, {"target", waypointOfLeg(i) + 1}, {"ok", L.ok}, {"dist", L.ok ? fmtDist(L.dist) : QString()}, {"time", L.ok ? fmtTime(L.time) : QString()},
                            {"slope", L.ok ? QString::number(L.maxSlope, 'f', 1) + QString::fromUtf8("°") : QString()},
                            {"battery", L.ok ? QString("%1 > %2").arg(L.batStart, 0, 'f', 0).arg(L.batEnd, 0, 'f', 0) : QString()},
                            {"plan", QString::number(L.planMs, 'f', 0) + " ms"}, {"nodes", QLocale().toString(L.expanded)}, {"reject", L.reject}, {"message", L.reject == "search_limit" ? L.message + ". The search ran out of its memory cap before finding an answer, which is not the same as unreachable. Try switching off Sunlight only, adding a waypoint partway to shorten the leg, or using Fastest." : L.message}});
  }
  return l;
}
QString Backend::alerts() const {
  const RouteView& R = route_;
  QStringList a;
  if (!R.valid) return {};
  if (!R.ok && R.failedLeg >= 0 && R.failedLeg < R.legs.size())
    a << QString("Leg %1 could not be planned (%2). Earlier legs are still shown.").arg(R.failedLeg + 1).arg(R.legs[R.failedLeg].reject);
  if (R.minWh < R.floorWh) a << "Projected battery goes below the floor.";
  for (int i = 0; i < R.legs.size(); ++i)
    if (R.legs[i].ok && R.legs[i].curvViolations > 0) a << QString("Leg %1: %2 corner(s) tighter than the minimum turn radius.").arg(i + 1).arg(R.legs[i].curvViolations);
  return a.join(" ");
}

// ------------------------------------------------------------------------------------------------ search replay
double Backend::playTotal() const {
  double n = 0;
  for (const TraceLeg& t : route_.traces) n += t.x.size();
  return n;
}
void Backend::setSearchVisible(bool v) {
  searchVisible_ = v;
  if (!v) { playing_ = false; playTimer_->stop(); playPos_ = playTotal(); }
  emit playbackChanged(); emit viewNeedsRedraw();
}
void Backend::setPlayPos(double v) {
  playPos_ = std::min(playTotal(), std::max(0.0, v));
  if (playing_ && playPos_ >= playTotal()) { playing_ = false; playTimer_->stop(); }
  emit playbackChanged(); emit viewNeedsRedraw();
}
void Backend::setPlaySpeed(double v) { playSpeed_ = std::min(64.0, std::max(0.1, v)); emit playbackChanged(); }
void Backend::togglePlay() {
  if (playing_) { playing_ = false; playTimer_->stop(); }
  else if (hasTrace()) { if (playPos_ >= playTotal()) playPos_ = 0; searchVisible_ = true; playing_ = true; playTimer_->start(); }
  emit playbackChanged(); emit viewNeedsRedraw();
}
void Backend::restartSearch() { if (!hasTrace()) return; searchVisible_ = true; playPos_ = 0; playing_ = true; playTimer_->start(); emit playbackChanged(); emit viewNeedsRedraw(); }
void Backend::skipSearch() { playing_ = false; playTimer_->stop(); playPos_ = playTotal(); emit playbackChanged(); emit viewNeedsRedraw(); }

int Backend::traceShown(int leg) const {
  if (leg < 0 || leg >= route_.traces.size()) return 0;
  double off = 0;
  for (int i = 0; i < leg; ++i) off += route_.traces[i].x.size();
  return int(std::min<double>(route_.traces[leg].x.size(), std::max(0.0, playPos_ - off)));
}
bool Backend::legSearchDone(int leg) const {
  if (!searchVisible_ || route_.traces.isEmpty()) return true;  // replay off or no trace: show results straight away
  if (leg < 0 || leg >= route_.traces.size()) return true;
  return traceShown(leg) >= route_.traces[leg].x.size();
}
int Backend::activeLeg() const {  // first leg whose search has not finished replaying; -1 when all are done
  if (!searchVisible_) return -1;
  for (int i = 0; i < route_.traces.size(); ++i)
    if (traceShown(i) < route_.traces[i].x.size()) return i;
  return -1;
}
QString Backend::traceInfo() const {
  if (!route_.valid || route_.traces.isEmpty()) return {};
  qint64 total = 0; bool trunc = false;
  for (const TraceLeg& t : route_.traces) { total += t.expanded; trunc = trunc || t.truncated; }
  QString s = QString("%1 nodes expanded").arg(QLocale().toString(total));
  if (trunc) s += " (replay shows the first part)";
  const int a = activeLeg();
  if (searchVisible_ && a >= 0 && playPos_ < playTotal()) s = QString("Searching leg %1 of %2 - ").arg(a + 1).arg(route_.traces.size()) + s;
  if (route_.planCellM > 0) s += QString(" | planning cell %1 m").arg(route_.planCellM, 0, 'f', route_.planCellM < 10 ? 0 : 0);
  return s;
}
