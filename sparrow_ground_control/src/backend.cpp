#include "backend.h"
#include <QFile>
#include <QJsonArray>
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
    L.planMs = lo["planning_ms"].toDouble(); L.curvViolations = lo["curvature_violations"].toInt();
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
  return R;
}

// ------------------------------------------------------------------------------------------------ planning worker
QByteArray Backend::runPlan(const TerrainSource* t, const QJsonObject& q) {
  auto fatal = [](const QString& m) { return QJsonDocument(QJsonObject{{"schema", "sparrow-route-1"}, {"ok", false}, {"fatal", m}}).toJson(QJsonDocument::Compact); };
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

  // Planning window: bounding box of the route plus a margin, clipped to the map. The planner holds its grid in RAM,
  // so a multi-GB map is planned through a window, never loaded whole.
  const double span = std::max(maxx - minx, maxy - miny), margin = std::max(200.0, 0.3 * span);
  const double c = t->cell();
  const int x0 = int(std::floor((minx - margin - t->originX()) / c)), x1 = int(std::ceil((maxx + margin - t->originX()) / c)) + 1;
  const int y0 = int(std::floor((miny - margin - t->originY()) / c)), y1 = int(std::ceil((maxy + margin - t->originY()) / c)) + 1;
  const long long cells = (long long)(std::min(x1, t->w()) - std::max(x0, 0)) * (std::min(y1, t->h()) - std::max(y0, 0));
  constexpr long long kMaxCells = 1536LL * 1536LL;  // TBD - placeholder planning-window cap, to be set from Orin memory/time
  if (cells > kMaxCells)
    return fatal("route spans too much terrain for one planning window (" + QString::number(cells) + " cells, cap " + QString::number(kMaxCells) + "). Add intermediate waypoints or plan a shorter route.");
  HeightGrid g;
  if (!t->crop(x0, y0, x1, y1, g)) return fatal("planning window is outside the map");

  PlannerSettings set;
  set.fastest.battery.enabled = true;  // battery floor is a HARD constraint in the app
  set.safest.battery.enabled = true;
  TraverseConfig& cfg = rq.mode == Mode::Safest ? set.safest : set.fastest;
  const double climb = q["climb_deg"].toDouble(-1), cross = q["cross_deg"].toDouble(-1);
  if (climb >= 1 && cross >= 1) { cfg.slope.climb_deg = climb; cfg.slope.cross_deg = cross; }  // 25 vs 30 deg stays a parameter
  set.sun_slot_offset = q["sun_offset"].toInt(0);
  TraversePlanner tp(std::move(g), set);
  tp.setBatteryEps(0.05);
  for (const QJsonValue& kv : q["keepout"].toArray()) {
    const QJsonArray k = kv.toArray();
    if (k.size() == 4) tp.addKeepoutRect(k[0].toDouble(), k[1].toDouble(), k[2].toDouble(), k[3].toDouble());
  }
  RoutePlanner rp(tp);
  const RouteResult R = rp.plan(rq);
  return QByteArray::fromStdString(toJson(R, rq.mode, rq.sunlight_only));
}

// ------------------------------------------------------------------------------------------------ Backend
Backend::Backend(QObject* parent)
    : QObject(parent), terrain_(std::make_unique<TerrainSource>()), link_(std::make_unique<StandaloneLink>()),
      debounce_(new QTimer(this)), watcher_(new QFutureWatcher<QByteArray>(this)) {
  debounce_->setSingleShot(true);
  debounce_->setInterval(350);
  connect(debounce_, &QTimer::timeout, this, &Backend::planNow);
  connect(watcher_, &QFutureWatcher<QByteArray>::finished, this, [this] {
    const QByteArray out = watcher_->result();
    if (pending_) { pending_ = false; planNow(); return; }  // inputs changed while planning: this answer is stale
    QString err;
    const RouteView rv = parseRoute(QJsonDocument::fromJson(out).object(), &err);
    if (!rv.valid) {
      route_ = RouteView(); emit routeChanged(); emit viewNeedsRedraw();
      setPlanState("error", "bad"); emit toast("Plan failed: " + err, true);
      return;
    }
    applyResult(rv);
    setPlanState(rv.ok ? QString("planned in %1 ms").arg(rv.planMs, 0, 'f', 0) : QString("REJECTED"), rv.ok ? "ok" : "bad");
  });
}

Backend::~Backend() {
  cancelOverview_ = true;
  if (overviewThread_.joinable()) overviewThread_.join();
  watcher_->waitForFinished();
}

bool Backend::openTerrain(const QString& path, QString* err) {
  if (!terrain_->open(path, err)) return false;
  emit terrainChanged();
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
void Backend::setAutoPlan(bool v) { autoPlan_ = v; emit settingsChanged(); if (v) changed(); }
void Backend::setShowSteep(bool v) { showSteep_ = v; emit settingsChanged(); emit viewNeedsRedraw(); }
void Backend::setTool(const QString& t) { if (t == tool_) return; tool_ = t; emit toolChanged(); }

void Backend::changed() {
  emit waypointsChanged(); emit viewNeedsRedraw();
  if (!autoPlan_) { setPlanState("changed - press Plan now", "warn"); return; }
  if (watcher_->isRunning()) pending_ = true;
  debounce_->start();
}

void Backend::addWaypoint(double x, double y) {
  if (!terrain_->contains(x, y)) { emit toast("That point is outside the map.", true); return; }
  wps_.push_back({x, y}); changed();
}
void Backend::moveWaypoint(int i, double x, double y) {
  if (i < 0 || i >= wps_.size() || !terrain_->contains(x, y)) return;
  wps_[i] = {x, y}; emit waypointsChanged(); emit viewNeedsRedraw();
}
void Backend::commitMove() { changed(); }
void Backend::removeWaypoint(int i) { if (i < 0 || i >= wps_.size()) return; wps_.remove(i); changed(); }
void Backend::clearWaypoints() { wps_.clear(); route_ = RouteView(); emit routeChanged(); changed(); }
void Backend::setRover(double x, double y) {
  if (!terrain_->contains(x, y)) { emit toast("That point is outside the map.", true); return; }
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
  QJsonObject q{{"start", QJsonArray{rover_.x(), rover_.y()}}, {"waypoints", wp}, {"mode", mode_}, {"sunlight", sunlight_},
                {"sun_offset", sunOffset_}, {"battery_wh", batteryWh_}, {"keepout", ko}, {"climb_deg", climbDeg_},
                {"cross_deg", std::min(crossDef, climbDeg_)}};
  ok = true;
  return QJsonDocument(q).toJson(QJsonDocument::Compact);
}

void Backend::planNow() {
  debounce_->stop();
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  if (!ok) { route_ = RouteView(); emit routeChanged(); emit viewNeedsRedraw(); setPlanState(wps_.isEmpty() ? "idle" : "idle - " + err, "idle"); return; }
  if (watcher_->isRunning()) { pending_ = true; return; }
  setPlanState("planning...", "warn");
  const QJsonObject q = QJsonDocument::fromJson(req).object();
  const TerrainSource* t = terrain_.get();
  watcher_->setFuture(QtConcurrent::run([t, q] { return Backend::runPlan(t, q); }));
}

RouteView Backend::planBlocking() {
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  if (!ok) { RouteView r; r.fatal = err; return r; }
  RouteView rv = parseRoute(QJsonDocument::fromJson(runPlan(terrain_.get(), QJsonDocument::fromJson(req).object())).object(), &err);
  if (rv.valid) applyResult(rv);
  return rv;
}

void Backend::applyResult(const RouteView& rv) {
  route_ = rv; hover_ = -1;
  emit routeChanged(); emit waypointsChanged(); emit viewNeedsRedraw();
}

void Backend::requestStop() {
  const StopResult r = link_->requestStop();
  emit toast(r.sent ? "Stop requested. Confirm the rover has actually stopped."
                    : "NOT SENT: " + r.reason + ". This button is a software REQUEST; the hardware E-stop is the real stop.", !r.sent);
}

// ------------------------------------------------------------------------------------------------ export / import
bool Backend::exportPlan(const QString& path) {
  if (!route_.valid) { emit toast("Nothing to export yet.", true); return false; }
  bool ok; QString err;
  const QByteArray req = buildRequest(ok, err);
  // Re-plan synchronously so the file holds exactly what is on screen, then append the request that produced it.
  QByteArray out = ok ? runPlan(terrain_.get(), QJsonDocument::fromJson(req).object()) : QByteArray();
  if (out.isEmpty()) { emit toast("Export failed: " + err, true); return false; }
  QJsonObject o = QJsonDocument::fromJson(out).object();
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
  const QJsonDocument d = QJsonDocument::fromJson(f.readAll(), &pe);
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
  rover_ = from; hasRover_ = true; wps_ = w; mode_ = rv.mode; sunlight_ = rv.sun;
  applyResult(rv);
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
    l.push_back(QVariantMap{{"x", wps_[i].x()}, {"y", wps_[i].y()}, {"failed", failedLeg() == i}, {"text", QString("%1, %2 m").arg(wps_[i].x(), 0, 'f', 0).arg(wps_[i].y(), 0, 'f', 0)}});
  return l;
}

QVariantMap Backend::summary() const {
  const RouteView& R = route_;
  if (!R.valid) return {};
  return {{"ok", R.ok}, {"distance", fmtDist(R.dist)}, {"time", fmtTime(R.time)}, {"endWh", QString::number(R.endWh, 'f', 1) + " Wh"},
          {"minWh", QString::number(R.minWh, 'f', 1) + " Wh"}, {"low", R.minWh < R.floorWh}, {"mode", R.mode + (R.sun ? " + sunlight" : "")},
          {"planMs", QString::number(R.planMs, 'f', 0) + " ms"}, {"nearFloor", R.minWh < R.floorWh + 20}};
}
QVariantList Backend::legs() const {
  QVariantList l;
  for (int i = 0; i < route_.legs.size(); ++i) {
    const LegView& L = route_.legs[i];
    l.push_back(QVariantMap{{"index", i + 1}, {"ok", L.ok}, {"dist", L.ok ? fmtDist(L.dist) : QString()}, {"time", L.ok ? fmtTime(L.time) : QString()},
                            {"slope", L.ok ? QString::number(L.maxSlope, 'f', 1) + QString::fromUtf8("°") : QString()},
                            {"battery", L.ok ? QString("%1 > %2").arg(L.batStart, 0, 'f', 0).arg(L.batEnd, 0, 'f', 0) : QString()},
                            {"plan", QString::number(L.planMs, 'f', 0) + " ms"}, {"reject", L.reject}, {"message", L.message}});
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
