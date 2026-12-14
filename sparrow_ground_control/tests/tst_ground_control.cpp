// QtTest suite for the ground-control backend (terrain access, multi-waypoint planning, import/export, stop request).
#include <QJsonDocument>
#include <QJsonObject>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <QQuickWindow>
#include "backend.h"
#include "map_view.h"
#include "sparrow_traverse/grid_file.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

namespace {
QString makeGrid(const QTemporaryDir& d, int n, double cell = 5.0, bool ridge = true, const char* name = "g.spgrid") {
  sparrow::TerrainParams p;
  p.w = p.h = n; p.cell = cell; p.seed = 7; p.noise_amp_m = 6.0; p.ridge = ridge; p.n_craters = ridge ? 4 : 0;
  const QString path = d.filePath(name);
  std::string err;
  if (!sparrow::writeGridFile(path.toStdString(), sparrow::generateTerrain(p), &err)) qFatal("grid write failed: %s", err.c_str());
  return path;
}
}  // namespace

class GroundControlTests : public QObject {
  Q_OBJECT
 private slots:
  void terrainOpenValidatesFiles() {
    QTemporaryDir d;
    TerrainSource t;
    QString err;
    QVERIFY(!t.open(d.filePath("missing.spgrid"), &err));
    QFile bad(d.filePath("bad.spgrid")); QVERIFY(bad.open(QIODevice::WriteOnly)); bad.write("NOTAGRID and some more bytes to pass the length check....."); bad.close();
    QVERIFY(!t.open(d.filePath("bad.spgrid"), &err)); QVERIFY(err.contains("magic"));
    const QString g = makeGrid(d, 32);
    QFile f(g); QVERIFY(f.open(QIODevice::ReadWrite)); f.resize(f.size() - 4); f.close();  // truncated
    QVERIFY(!t.open(g, &err)); QVERIFY(err.contains("size"));
    const QString ok = makeGrid(d, 32, 5.0, true, "ok.spgrid");
    QVERIFY2(t.open(ok, &err), qPrintable(err));
    QCOMPARE(t.w(), 32); QCOMPARE(t.h(), 32); QCOMPARE(t.cell(), 5.0);
  }
  void overviewsAndRender() {
    QTemporaryDir d;
    TerrainSource t; QString err;
    QVERIFY2(t.open(makeGrid(d, 300), &err), qPrintable(err));
    QVERIFY(!t.overviewsReady());
    QVERIFY(t.buildOverviews());
    QVERIFY(t.overviewsReady());
    QVERIFY(t.levelCount() >= 4);
    QVERIFY(t.zMax() > t.zMin());
    // zoomed out: the coarse level is used, and the image is mostly opaque
    const MapView v = t.fit(400, 300);
    QImage a = t.render(v, 400, 300, 25.0);
    QCOMPARE(a.size(), QSize(400, 300));
    int opaque = 0; for (int y = 0; y < a.height(); ++y) for (int x = 0; x < a.width(); ++x) opaque += qAlpha(a.pixel(x, y)) == 255;
    QVERIFY(opaque > 400 * 300 * 0.6);
    // the steep overlay really changes pixels (the demo ridge is far steeper than 25 deg)
    QImage b = t.render(v, 400, 300, 0.0);
    QVERIFY(a != b);
    // zoomed far in: still renders from the base grid
    MapView z = v; z.s = 20; z.vx = 700; z.vy = 700;
    QVERIFY(!t.render(z, 200, 200, 25).isNull());
  }
  void elevationMatchesGridAndOutsideIsFalse() {
    QTemporaryDir d;
    TerrainSource t; QString err;
    QVERIFY2(t.open(makeGrid(d, 64), &err), qPrintable(err));
    sparrow::HeightGrid g; QVERIFY(t.crop(0, 0, 64, 64, g));
    QCOMPARE(g.w, 64);
    QVERIFY(qAbs(t.elevation(10 * 5.0, 20 * 5.0) - g.at(10, 20)) < 1e-4);
    QVERIFY(t.contains(0, 0)); QVERIFY(!t.contains(-100, 0)); QVERIFY(!t.contains(0, 1e6));
    sparrow::HeightGrid c; QVERIFY(t.crop(10, 20, 30, 40, c));
    QCOMPARE(c.w, 20); QCOMPARE(c.origin_x, 50.0); QCOMPARE(c.origin_y, 100.0);
    QCOMPARE(c.at(0, 0), g.at(10, 20));
    QVERIFY(!t.crop(5, 5, 6, 6, c));  // too small to plan on
  }
  void multiWaypointPlanThroughRidgeGap() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 50);
    b.addWaypoint(150, 100);
    b.addWaypoint(150, 500);
    b.addWaypoint(500, 320);  // beyond the ridge, through the gap
    const RouteView r = b.planBlocking();
    QVERIFY2(r.valid && r.ok, qPrintable(r.fatal));
    QCOMPARE(r.legs.size(), 3);
    QVERIFY(r.dist > 700);
    QVERIFY(r.endWh < 330 && r.endWh >= r.floorWh);
    QVERIFY(!r.samples.isEmpty());
    // samples are ordered and carry the battery downwards
    for (int i = 1; i < r.samples.size(); ++i) { QVERIFY(r.samples[i].d >= r.samples[i - 1].d); QVERIFY(r.samples[i].wh <= r.samples[i - 1].wh + 1e-6); }
    QCOMPARE(r.boundsD.size(), 3);
    QVERIFY(qAbs(r.boundsD.last() - r.dist) < 1e-6);
    // every sample lies on the map
    for (const Sample& s : r.samples) QVERIFY(b.terrain().contains(s.x, s.y));
    QVERIFY(b.hasRoute());
    QVERIFY(b.summary().value("ok").toBool());
  }
  void rejectedLegIsReportedAndEarlierLegsKept() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 50);
    b.addWaypoint(150, 100);
    b.addWaypoint(320, 100);  // on the 65 m ridge wall
    const RouteView r = b.planBlocking();
    QVERIFY(r.valid);
    QVERIFY(!r.ok);
    QCOMPARE(r.failedLeg, 1);
    QCOMPARE(r.legs.size(), 2);
    QVERIFY(r.legs[0].ok);
    QCOMPARE(r.legs[1].reject, QString("goal_unreachable"));
    QVERIFY(b.alerts().contains("Leg 2"));
    QCOMPARE(b.failedLeg(), 1);
  }
  void safestAndSlopeOverride() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 50); b.addWaypoint(500, 500);
    const RouteView f = b.planBlocking();
    b.setMode("safest");
    QCOMPARE(b.climbDeg(), 16.0);  // untouched slope field follows the mode default
    const RouteView s = b.planBlocking();
    QVERIFY(f.ok && s.ok);
    QVERIFY(s.legs[0].maxSlope <= 16.5);
    QVERIFY(s.time >= f.time * 0.98);
    b.setClimbDeg(20);
    b.setMode("fastest");
    QCOMPARE(b.climbDeg(), 20.0);  // user-set value is kept across mode changes
  }
  void keepoutForcesDetour() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 320); b.addWaypoint(550, 320);
    const RouteView straight = b.planBlocking();
    b.addKeepout(250, 200, 350, 440);
    const RouteView detour = b.planBlocking();
    QVERIFY(straight.ok && detour.ok);
    QVERIFY(detour.dist > straight.dist + 20);
    for (const QPointF& p : detour.legs[0].path) QVERIFY(!(p.x() > 250 && p.x() < 350 && p.y() > 200 && p.y() < 440));
  }
  void planNeedsRoverAndWaypoint() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64), &err), qPrintable(err));
    b.setAutoPlan(false);
    QVERIFY(!b.planBlocking().valid);
    b.setRover(20, 20);
    QVERIFY(!b.planBlocking().valid);
  }
  void waypointOutsideMapIsRefused() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64), &err), qPrintable(err));
    QSignalSpy toast(&b, &Backend::toast);
    b.addWaypoint(-500, 10);
    QCOMPARE(b.wps().size(), 0);
    QCOMPARE(toast.count(), 1);
    QVERIFY(toast.at(0).at(1).toBool());
  }
  void longRouteIsPlannedOnACoarserGrid() {
    QTemporaryDir d;
    Backend b; QString err;
    // 2400 x 2400 cells (12 km). A 5 km-span route plus its 30% margin needs more than the planner's 1536^2-cell
    // window at 5 m, so it is planned block-averaged by 2. (A corner-to-corner 17 km route would need more than 330 Wh.)
    QVERIFY2(b.openTerrain(makeGrid(d, 2400, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setPlanWindowCells(1536LL * 1536LL);  // the old cap, so this small test grid still needs decimation
    b.setRover(3500, 3500); b.addWaypoint(8500, 8500);
    const RouteView r = b.planBlocking();
    QVERIFY2(r.valid, qPrintable(r.fatal));
    QCOMPARE(r.planCellM, 10.0);  // block-averaged by 2
    QVERIFY(r.ok);
    QVERIFY(r.dist > 7000 && r.dist < 9000);  // ~ the 7.1 km diagonal
    QVERIFY(b.summary().value("cell").toString().contains("10"));
    QVERIFY(qAbs(b.route().legs[0].path.first().x() - 3500) < 60 && qAbs(b.route().legs[0].path.last().x() - 8500) < 60);  // map-frame coordinates preserved
  }
  void shortRouteKeepsFullResolution() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 400, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(100, 100); b.addWaypoint(900, 700);
    const RouteView r = b.planBlocking();
    QVERIFY(r.valid && r.ok);
    QCOMPARE(r.planCellM, 5.0);
  }
  void planNowSaysWhyWhenItCannotRun() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    QSignalSpy toast(&b, &Backend::toast);
    QVERIFY(b.hasRover());           // a default rover exists, so Plan works straight away
    b.planNow();                     // ...but there are no waypoints yet
    QCOMPARE(toast.count(), 1);
    QVERIFY(toast.at(0).at(0).toString().contains("waypoint"));
    QVERIFY(toast.at(0).at(1).toBool());
  }
  void defaultRoverIsOnTheMapWithData() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64), &err), qPrintable(err));
    QVERIFY(b.hasRover());
    QVERIFY(b.terrain().hasData(b.rover().x(), b.rover().y()));
  }
  void searchTraceIsRecordedAndReplayPositionsWork() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 50); b.addWaypoint(300, 300); b.addWaypoint(500, 150);
    const RouteView r = b.planBlocking();
    QVERIFY(r.ok);
    QCOMPARE(r.traces.size(), 2);
    for (const TraceLeg& t : r.traces) {
      QVERIFY(t.x.size() > 10); QCOMPARE(t.x.size(), t.y.size()); QCOMPARE(t.x.size(), t.parent.size());
      QCOMPARE(t.parent[0], -1);
      for (int i = 1; i < t.parent.size(); ++i) QVERIFY(t.parent[i] >= 0 && t.parent[i] < i);
      for (int i = 0; i < t.x.size(); ++i) QVERIFY(b.terrain().contains(t.x[i], t.y[i]));
    }
    QVERIFY(b.hasTrace());
    QCOMPARE(b.playPos(), b.playTotal());         // planBlocking leaves the replay finished
    QCOMPARE(b.activeLeg(), -1);
    b.setPlayPos(0);
    QCOMPARE(b.traceShown(0), 0); QCOMPARE(b.activeLeg(), 0);
    QVERIFY(!b.legSearchDone(0));                 // final path hidden until its search has been shown
    b.setPlayPos(r.traces[0].x.size());
    QVERIFY(b.legSearchDone(0)); QVERIFY(!b.legSearchDone(1)); QCOMPARE(b.activeLeg(), 1);
    b.setPlayPos(r.traces[0].x.size() + 5);
    QCOMPARE(b.traceShown(1), 5);
    b.skipSearch();
    QCOMPARE(b.activeLeg(), -1); QVERIFY(b.legSearchDone(1));
    b.setSearchVisible(false);
    QVERIFY(b.legSearchDone(0));                  // replay off: results are always shown
    QVERIFY(b.traceInfo().contains("nodes expanded"));
  }
  void noDataCellsAreRefusedRenderedAndAvoided() {
    QTemporaryDir d;
    // a grid with a no-data (NaN) block in the middle
    sparrow::TerrainParams p; p.w = p.h = 128; p.cell = 5.0; p.seed = 7; p.noise_amp_m = 3.0; p.ridge = false; p.n_craters = 0;
    sparrow::HeightGrid g = sparrow::generateTerrain(p);
    for (int y = 40; y < 90; ++y) for (int x = 55; x < 75; ++x) g.z[g.idx(x, y)] = std::numeric_limits<float>::quiet_NaN();
    const QString path = d.filePath("nan.spgrid"); std::string e2;
    QVERIFY(sparrow::writeGridFile(path.toStdString(), g, &e2));
    Backend b; QString err;
    QVERIFY2(b.openTerrain(path, &err), qPrintable(err));
    b.setAutoPlan(false);
    QVERIFY(!b.terrain().hasData(65 * 5.0, 60 * 5.0));
    QVERIFY(b.terrain().hasData(20 * 5.0, 20 * 5.0));
    QVERIFY(std::isnan(b.terrain().elevation(65 * 5.0, 60 * 5.0)));
    QSignalSpy toast(&b, &Backend::toast);
    b.addWaypoint(65 * 5.0, 60 * 5.0);            // on the blank area
    QCOMPARE(b.wps().size(), 0);
    QVERIFY(toast.count() == 1 && toast.at(0).at(0).toString().contains("No elevation data"));
    // overviews ignore NaN and rendering shows the hole without crashing
    QVERIFY(b.terrain().buildOverviews());
    QVERIFY(b.terrain().hasNoData());
    QVERIFY(std::isfinite(b.terrain().zMin()) && std::isfinite(b.terrain().zMax()));
    const QImage img = b.terrain().render(b.terrain().fit(400, 400), 400, 400, 25);
    QVERIFY(!img.isNull());
    // a route across the hole must go around it, never through
    b.setRover(20 * 5.0, 60 * 5.0); b.addWaypoint(110 * 5.0, 60 * 5.0);
    const RouteView r = b.planBlocking();
    QVERIFY2(r.valid && r.ok, qPrintable(r.fatal + (r.legs.isEmpty() ? "" : r.legs[0].message)));
    for (const QPointF& q : r.legs[0].path) QVERIFY(!(q.x() > 55 * 5.0 && q.x() < 75 * 5.0 && q.y() > 40 * 5.0 && q.y() < 90 * 5.0));  // never inside the hole itself
    QVERIFY(r.dist > 450 + 40);                   // longer than the 450 m straight line
  }
  void exportImportRoundTrip() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(50, 50); b.addWaypoint(150, 100); b.addWaypoint(150, 500);
    const RouteView r = b.planBlocking();
    QVERIFY(r.ok);
    const QString f = d.filePath("plan.json");
    QVERIFY(b.exportPlan(f));
    Backend b2;
    QVERIFY2(b2.openTerrain(makeGrid(d, 128, 5.0, true, "g2.spgrid"), &err), qPrintable(err));
    QVERIFY(b2.importPlan(f));
    QCOMPARE(b2.wps().size(), 2);
    QVERIFY(b2.hasRover());
    QVERIFY(qAbs(b2.route().dist - r.dist) < 1e-3);
    QCOMPARE(b2.route().samples.size(), r.samples.size());
    QCOMPARE(b2.planState(), QString("imported (not re-planned)"));
  }
  void importRejectsGarbage() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64), &err), qPrintable(err));
    auto write = [&](const char* name, const QByteArray& body) { QFile f(d.filePath(name)); if (!f.open(QIODevice::WriteOnly)) qFatal("tmp"); f.write(body); return d.filePath(name); };
    QVERIFY(!b.importPlan(write("a.json", "not json")));
    QVERIFY(!b.importPlan(write("b.json", R"({"schema":"other"})")));
    QVERIFY(!b.importPlan(write("c.json", R"({"schema":"sparrow-route-1","legs":[]})")));
    QVERIFY(!b.importPlan(write("d.json", R"({"schema":"sparrow-route-1","legs":[{"from":[1],"to":[2,3]}]})")));
    QVERIFY(!b.importPlan(write("e.json", R"({"schema":"sparrow-route-1","legs":[{"from":[1,2],"to":[99999,3],"ok":false}]})")));  // outside map
    QVERIFY(!b.importPlan(d.filePath("nope.json")));
    QVERIFY(!b.hasRoute());
  }
  void stopIsOnlyARequestAndSaysSo() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 32), &err), qPrintable(err));
    QSignalSpy toast(&b, &Backend::toast);
    b.requestStop();
    QCOMPARE(toast.count(), 1);
    const QString msg = toast.at(0).at(0).toString();
    QVERIFY(msg.contains("NOT SENT")); QVERIFY(msg.contains("hardware E-stop"));
    QVERIFY(toast.at(0).at(1).toBool());  // shown as an error: nothing was sent
  }
  void planIsOnlyRunByTheButtonByDefault() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    QVERIFY(!b.autoPlan());
    b.setRover(50, 50); b.addWaypoint(300, 300); b.addWaypoint(500, 150);
    QTest::qWait(900);  // longer than the old debounce: nothing may have been planned
    QVERIFY(!b.hasRoute());
    b.planNow();
    QTRY_VERIFY_WITH_TIMEOUT(b.hasRoute(), 20000);
  }
  void fastestOrderVisitsPointsInABetterSequence() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    // zig-zag order: far, near, far-ish. The shortest open tour is near -> mid -> far.
    b.setRover(50, 50); b.addWaypoint(500, 500); b.addWaypoint(100, 100); b.addWaypoint(300, 300);
    b.setOrderMode("given");
    const RouteView given = b.planBlocking();
    QVERIFY(given.ok);
    b.setOrderMode("fastest");
    const PlanOutput out = Backend::runPlan(&b.terrain(), QJsonDocument::fromJson(b.requestJson()).object(), false);
    QCOMPARE(out.order.size(), std::size_t(3));
    QCOMPARE(out.order[0], 1); QCOMPARE(out.order[1], 2); QCOMPARE(out.order[2], 0);
    const RouteView opt = parseRoute(QJsonDocument::fromJson(out.json).object());
    QVERIFY(opt.ok);
    QVERIFY(opt.time < given.time);
  }
  void shadedReliefImageIsValidatedAndUsed() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 64, 5.0, false), &err), qPrintable(err));
    auto writeImg = [&](const QString& name, qint32 w, qint32 h, double cell, quint8 fillv) {
      QFile f(d.filePath(name)); QVERIFY(f.open(QIODevice::WriteOnly));
      f.write("SPIMG001", 8); f.write(reinterpret_cast<const char*>(&w), 4); f.write(reinterpret_cast<const char*>(&h), 4);
      const double o = 0.0; f.write(reinterpret_cast<const char*>(&cell), 8); f.write(reinterpret_cast<const char*>(&o), 8); f.write(reinterpret_cast<const char*>(&o), 8);
      f.write(QByteArray(int(w) * int(h), char(fillv)));
    };
    writeImg("bad.spimg", 32, 32, 5.0, 150);   // wrong size: must be refused, not drawn misaligned
    QVERIFY(!b.openImage(d.filePath("bad.spimg"), &err)); QVERIFY(err.contains("match"));
    writeImg("ok.spimg", 64, 64, 5.0, 240);    // bright flat image
    QVERIFY2(b.openImage(d.filePath("ok.spimg"), &err), qPrintable(err));
    QVERIFY(b.hasImage());
    b.terrain().buildOverviews();
    const MapView v = b.terrain().fit(200, 200);
    const QImage withImg = b.terrain().render(v, 200, 200, 0, 0, false);
    QVERIFY(qGray(withImg.pixel(100, 100)) > 150);  // takes its brightness from the image
    const QImage contourImg = b.terrain().render(v, 200, 200, 0, 0, true);
    QVERIFY(contourImg != withImg);                 // contour lines were drawn
  }
  void fastestOrderKeepsWaypointNumbersAndShowsTheOtherRoute() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setRover(50, 50);
    b.addWaypoint(500, 500); b.addWaypoint(100, 100); b.addWaypoint(300, 300);  // #1 far, #2 near, #3 middle
    QVERIFY(!b.orderInfo().value("visible").toBool());  // "As placed": nothing to explain
    b.setOrderMode("fastest");
    b.planNow();
    QTRY_VERIFY_WITH_TIMEOUT(b.hasRoute() && b.route().ok, 60000);
    // numbers did NOT move: waypoint 1 is still the one placed first
    QCOMPARE(b.wps()[0], QPointF(500, 500)); QCOMPARE(b.wps()[1], QPointF(100, 100)); QCOMPARE(b.wps()[2], QPointF(300, 300));
    const QVariantMap oi = b.orderInfo();
    QVERIFY(oi.value("visible").toBool());
    QCOMPARE(oi.value("fastestSeq").toString().replace(QString::fromUtf8("  \u2192  "), ","), QString("2,3,1"));
    QCOMPARE(oi.value("placedSeq").toString().replace(QString::fromUtf8("  \u2192  "), ","), QString("1,2,3"));
    QVERIFY(oi.value("hasAlt").toBool());
    QVERIFY2(oi.value("saving").toString().contains("saves"), qPrintable(oi.value("saving").toString()));
    QVERIFY(b.altRoute().valid && b.altRoute().ok);
    QVERIFY(b.altRoute().time > b.route().time);  // the as-placed route really is slower
    const QVariantList legs = b.legs();
    QCOMPARE(legs.at(0).toMap().value("target").toInt(), 2);
    QCOMPARE(legs.at(1).toMap().value("target").toInt(), 3);
    QCOMPARE(legs.at(2).toMap().value("target").toInt(), 1);
    // each waypoint maps to the leg that arrives at it
    QCOMPARE(b.legOfWaypoint(0), 2); QCOMPARE(b.legOfWaypoint(1), 0); QCOMPARE(b.legOfWaypoint(2), 1);
    b.addWaypoint(200, 400);                                    // any edit invalidates the explanation
    QVERIFY(!b.orderInfo().value("visible").toBool());
  }
  void pdfReportIsWrittenWithSeveralPages() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setRover(50, 50); b.addWaypoint(300, 300); b.addWaypoint(500, 150);
    QVERIFY(b.planBlocking().ok);
    const QString path = d.filePath("report.pdf");
    QVERIFY(b.exportPlan(path));
    QFile f(path); QVERIFY(f.open(QIODevice::ReadOnly));
    const QByteArray raw = f.readAll();
    QVERIFY(raw.startsWith("%PDF-"));
    QVERIFY2(raw.size() > 20000, "report looks empty");  // has a map image and charts
    QVERIFY(raw.count("/Type /Page\n") + raw.count("/Type /Page ") + raw.count("/Type/Page") >= 1);
    // refuses to write a report with nothing planned
    Backend empty; QVERIFY(empty.openTerrain(makeGrid(d, 64), &err));
    QVERIFY(!empty.exportPlan(d.filePath("none.pdf")));
  }
  void csvExportHasEverySampleAndEnergyColumns() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setRover(50, 50); b.addWaypoint(300, 300);
    QVERIFY(b.planBlocking().ok);
    const auto& S = b.route().samples;
    QVERIFY(S.size() > 3);
    QVERIFY(S.last().used > 0); QCOMPARE(S.first().used, 0.0);
    bool anyPower = false; for (const Sample& s : S) anyPower = anyPower || s.pw > 0;
    QVERIFY(anyPower);
    const QString path = d.filePath("out.csv");
    QVERIFY(b.exportPlan(path));
    QFile f(path); QVERIFY(f.open(QIODevice::ReadOnly));
    const QList<QByteArray> lines = f.readAll().split('\n');
    int dataRows = 0; bool header = false;
    for (const QByteArray& l : lines) { if (l.startsWith("leg,to_waypoint,x_m")) header = true; else if (header && !l.isEmpty()) ++dataRows; }
    QVERIFY(header); QCOMPARE(dataRows, int(S.size()));
  }
  void autoPlanRunsOnWorkerAndDeliversResult() {
    QTemporaryDir d;
    Backend b; QString err;
    b.setAutoPlan(true);
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    QSignalSpy routed(&b, &Backend::routeChanged);
    b.setRover(50, 50);
    b.addWaypoint(400, 400);
    QTRY_VERIFY_WITH_TIMEOUT(b.hasRoute() && b.route().ok, 20000);
    QVERIFY(routed.count() >= 1);
    // a change while idle triggers a fresh plan with the new data
    const double before = b.route().dist;
    b.addWaypoint(100, 500);
    QTRY_VERIFY_WITH_TIMEOUT(b.route().legs.size() == 2, 20000);
    QVERIFY(b.route().dist > before);
  }
  void mouseInteractions() {
    QTemporaryDir d;
    Backend b; QString err;
    QVERIFY2(b.openTerrain(makeGrid(d, 128, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    QQuickWindow w; w.resize(800, 600); w.show();
    MapViewItem m; m.setParentItem(w.contentItem()); m.setBackend(&b); m.setSize(QSizeF(800, 600)); m.fit();
    auto world = [&](QPointF px) { const MapView v = m.view(); return QPointF(px.x() / v.s + v.vx, (600 - px.y()) / v.s + v.vy); };
    auto pix = [&](QPointF wd) { const MapView v = m.view(); return QPointF((wd.x() - v.vx) * v.s, 600 - (wd.y() - v.vy) * v.s); };
    // default tool is Pan: clicking the map places nothing
    QCOMPARE(b.tool(), QString("pan"));
    const bool hadRover = b.hasRover();
    const QPointF roverBefore = b.rover();
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(300, 300));
    QCOMPARE(b.wps().size(), 0);
    QCOMPARE(b.rover(), roverBefore); QCOMPARE(b.hasRover(), hadRover);
    // with the waypoint tool, a DRAG on empty map pans it and adds nothing; a plain click adds
    b.setTool("wp");
    {
      const MapView v0 = m.view();
      QTest::mousePress(&w, Qt::LeftButton, {}, QPoint(300, 300));
      QTest::mouseMove(&w, QPoint(340, 330));
      QTest::mouseRelease(&w, Qt::LeftButton, {}, QPoint(340, 330));
      QCOMPARE(b.wps().size(), 0);
      QVERIFY(std::fabs(m.view().vx - v0.vx) > 1e-6 || std::fabs(m.view().vy - v0.vy) > 1e-6);
      m.fit();
    }
    // rover tool, then waypoint tool
    b.setTool("rover");
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(200, 450));
    QVERIFY(b.hasRover());
    QVERIFY(QLineF(b.rover(), world(QPointF(200, 450))).length() < 1e-6);
    b.setTool("wp");
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(400, 300));
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(600, 200));
    QCOMPARE(b.wps().size(), 2);
    QVERIFY(QLineF(b.wps()[0], world(QPointF(400, 300))).length() < 1e-6);
    // drag waypoint 1 elsewhere (press ON it, move, release)
    const QPoint from = pix(b.wps()[0]).toPoint();
    QTest::mousePress(&w, Qt::LeftButton, {}, from);
    QTest::mouseMove(&w, QPoint(450, 350));
    QTest::mouseRelease(&w, Qt::LeftButton, {}, QPoint(450, 350));
    QCOMPARE(b.wps().size(), 2);  // dragging must not add a third
    QVERIFY(QLineF(b.wps()[0], world(QPointF(450, 350))).length() < 3.0);
    // right-click on a waypoint removes it
    QTest::mouseClick(&w, Qt::RightButton, {}, pix(b.wps()[1]).toPoint());
    QCOMPARE(b.wps().size(), 1);
    // keep-out tool: a drag makes a rectangle, a tiny click does not
    b.setTool("keep");
    QTest::mousePress(&w, Qt::LeftButton, {}, QPoint(100, 100));
    QTest::mouseMove(&w, QPoint(200, 160));
    QTest::mouseRelease(&w, Qt::LeftButton, {}, QPoint(200, 160));
    QCOMPARE(b.keepouts().size(), 1);
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(300, 100));
    QCOMPARE(b.keepouts().size(), 1);
    // pan tool moves the view without touching the route
    b.setTool("pan");
    const MapView v0 = m.view();
    QTest::mousePress(&w, Qt::LeftButton, {}, QPoint(300, 300));
    QTest::mouseMove(&w, QPoint(340, 300));
    QTest::mouseRelease(&w, Qt::LeftButton, {}, QPoint(340, 300));
    QVERIFY(m.view().vx < v0.vx);
    QCOMPARE(b.wps().size(), 1);
    // clicking outside the map is refused (the map is smaller than the window after fit())
    b.setTool("wp");
    QSignalSpy toast(&b, &Backend::toast);
    QTest::mouseClick(&w, Qt::LeftButton, {}, QPoint(2, 2));
    QVERIFY(toast.count() >= 1 || b.wps().size() == 1);
    m.zoomBy(2.0);
    QVERIFY(m.view().s > v0.s * 1.9);
  }
  void realTerrainPlanningStatistics() {  // manual: SPARROW_BIG_GRID=<real map>; prints how the planner behaves on real data
    const QString path = qEnvironmentVariable("SPARROW_BIG_GRID");
    if (path.isEmpty()) QSKIP("set SPARROW_BIG_GRID");
    TerrainSource t; QString err;
    QVERIFY2(t.open(path, &err), qPrintable(err));
    const double cx = t.originX() + t.widthM() / 2, cy = t.originY() + t.heightM() / 2;
    for (const char* mode : {"fastest", "safest"}) {
      QMap<QString, int> tally; double ms = 0, maxMs = 0; int n = 0; qint64 exp = 0;
      unsigned seed = 12345;
      auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / double(1 << 24); };
      for (int i = 0; i < 40; ++i) {
        const double ax = cx + (rnd() - 0.5) * 6000, ay = cy + (rnd() - 0.5) * 6000;
        const double ang = rnd() * 6.2832, d = 600 + rnd() * 1400;
        const double bx = ax + d * std::cos(ang), by = ay + d * std::sin(ang);
        if (!t.hasData(ax, ay) || !t.hasData(bx, by)) continue;
        QJsonArray wp; wp.push_back(QJsonArray{bx, by});  // (QJsonArray{QJsonArray{..}} would copy-construct, not nest)
        QJsonObject q{{"start", QJsonArray{ax, ay}}, {"waypoints", wp}, {"mode", mode}, {"sunlight", false},
                      {"battery_wh", 330.0}, {"keepout", QJsonArray()}, {"climb_deg", 25.0}, {"cross_deg", 25.0}};
        if (QString(mode) == "safest") { q["climb_deg"] = 16.0; q["cross_deg"] = 12.0; }
        const PlanOutput o = Backend::runPlan(&t, q, false);
        const RouteView r = parseRoute(QJsonDocument::fromJson(o.json).object());
        ++n;
        if (!r.valid) { tally["fatal: " + r.fatal.left(40)]++; continue; }
        tally[r.ok ? "ok" : r.legs[0].reject]++;
        ms += r.planMs; maxMs = std::max(maxMs, r.planMs); exp += r.legs[0].expanded;
      }
      qInfo("[%s] %d random 0.6-2 km legs near the pole: %s | mean %.0f ms, max %.0f ms, mean expanded %lld", mode, n,
            qPrintable(QStringList([&]{ QStringList l; for (auto it = tally.begin(); it != tally.end(); ++it) l << QString("%1=%2").arg(it.key()).arg(it.value()); return l; }()).join(", ")),
            n ? ms / n : 0, maxMs, n ? (long long)(exp / n) : 0LL);
    }
  }
  void realTerrainFromTheDefaultRover() {  // manual: SPARROW_BIG_GRID=<real map>; the app's start position, random targets
    const QString path = qEnvironmentVariable("SPARROW_BIG_GRID");
    if (path.isEmpty()) QSKIP("set SPARROW_BIG_GRID");
    Backend b; QString err;
    QVERIFY2(b.openTerrain(path, &err), qPrintable(err));
    const QPointF c = b.rover();
    unsigned seed = 777;
    auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / double(1 << 24); };
    for (const char* mode : {"fastest", "safest"}) {
      QMap<QString, int> tally; double ms = 0; qint64 exp = 0; int n = 0;
      for (int i = 0; i < qEnvironmentVariable("SPARROW_PROBE_N", "24").toInt(); ++i) {
        const double ang = rnd() * 6.2832, d = 150 + rnd() * qEnvironmentVariable("SPARROW_PROBE_DMAX", "1200").toDouble();
        const double bx = c.x() + d * std::cos(ang), by = c.y() + d * std::sin(ang);
        if (!b.terrain().hasData(bx, by)) continue;
        QJsonArray wp; wp.push_back(QJsonArray{bx, by});
        QJsonObject q{{"start", QJsonArray{c.x(), c.y()}}, {"waypoints", wp}, {"mode", mode}, {"sunlight", qEnvironmentVariableIntValue("SPARROW_PROBE_SUN") != 0}, {"battery_wh", 330.0},
                      {"keepout", QJsonArray()}, {"climb_deg", QString(mode) == "safest" ? 16.0 : 25.0}, {"cross_deg", QString(mode) == "safest" ? 12.0 : 25.0}};
        QElapsedTimer tm; tm.start();
        const PlanOutput o = Backend::runPlan(&b.terrain(), q, false);
        const RouteView r = parseRoute(QJsonDocument::fromJson(o.json).object());
        ++n; ms += double(tm.elapsed());
        tally[r.valid ? (r.ok ? QString("ok") : r.legs[0].reject) : QString("fatal")]++;
        if (r.valid) exp += r.legs[0].expanded;
      }
      QStringList l; for (auto it = tally.begin(); it != tally.end(); ++it) l << QString("%1=%2").arg(it.key()).arg(it.value());
      qInfo("[%s] from default rover (%.0f,%.0f): %d legs: %s | mean %.0f ms, mean expanded %lld", mode, c.x(), c.y(), n, qPrintable(l.join(", ")), n ? ms / n : 0, n ? (long long)(exp / n) : 0LL);
    }
  }
  void realTerrainOrderOptimiserTiming() {  // manual: SPARROW_BIG_GRID=<real map>
    const QString path = qEnvironmentVariable("SPARROW_BIG_GRID");
    if (path.isEmpty()) QSKIP("set SPARROW_BIG_GRID");
    Backend b; QString err;
    QVERIFY2(b.openTerrain(path, &err), qPrintable(err));
    const QPointF c = b.rover();
    QJsonArray wp;
    for (const QPointF& o : {QPointF(400, 300), QPointF(-300, 500), QPointF(600, -200), QPointF(-500, -400), QPointF(100, 800), QPointF(-700, 100)}) wp.push_back(QJsonArray{c.x() + o.x(), c.y() + o.y()});
    QJsonObject q{{"start", QJsonArray{c.x(), c.y()}}, {"waypoints", wp}, {"mode", "fastest"}, {"sunlight", false}, {"battery_wh", 330.0}, {"order", "optimize"},
                  {"keepout", QJsonArray()}, {"climb_deg", 25.0}, {"cross_deg", 25.0}};
    QElapsedTimer tm; tm.start();
    const PlanOutput o = Backend::runPlan(&b.terrain(), q, false);
    qInfo("order optimiser, 6 waypoints: order took %.0f ms, whole plan %lld ms, order = %d %d %d %d %d %d", o.orderMs, (long long)tm.elapsed(),
          o.order.size() > 0 ? o.order[0] : -1, o.order.size() > 1 ? o.order[1] : -1, o.order.size() > 2 ? o.order[2] : -1,
          o.order.size() > 3 ? o.order[3] : -1, o.order.size() > 4 ? o.order[4] : -1, o.order.size() > 5 ? o.order[5] : -1);
  }
  void bigGridOpensAndRendersQuickly() {  // manual scale check: SPARROW_BIG_GRID=/path/to/large.spgrid
    const QString path = qEnvironmentVariable("SPARROW_BIG_GRID");
    if (path.isEmpty()) QSKIP("set SPARROW_BIG_GRID to run the scale check");
    TerrainSource t; QString err;
    QElapsedTimer tm; tm.start();
    QVERIFY2(t.open(path, &err), qPrintable(err));
    qInfo("open (mmap): %lld ms  %d x %d cells", (long long)tm.elapsed(), t.w(), t.h());
    tm.restart(); QVERIFY(t.buildOverviews());
    qInfo("overviews: %lld ms, %d levels", (long long)tm.elapsed(), t.levelCount());
    const MapView v = t.fit(1100, 800);
    tm.restart(); QImage a = t.render(v, 1100, 800, 25); qInfo("render fit-all: %lld ms", (long long)tm.elapsed());
    MapView z = v; z.s *= 40; z.vx = t.originX() + t.widthM() * 0.4; z.vy = t.originY() + t.heightM() * 0.4;
    tm.restart(); QImage b = t.render(z, 1100, 800, 25); qInfo("render zoomed in: %lld ms", (long long)tm.elapsed());
    QVERIFY(!a.isNull() && !b.isNull());
  }
  void parseRouteRejectsMalformedProfiles() {
    QString err;
    const RouteView r = parseRoute(QJsonDocument::fromJson(R"({"schema":"sparrow-route-1","ok":true,"legs":[{"from":[0,0],"to":[1,1],"ok":true,"path":[[0,0],[1,1]],
      "stats":{},"profile":{"dist_m":[0,1],"time_s":[0],"z_m":[0,0],"slope_deg":[0,0],"battery_wh":[1,1]}}]})").object(), &err);
    QVERIFY(!r.valid);
    QVERIFY(err.contains("length"));
  }
};

QTEST_MAIN(GroundControlTests)
#include "tst_ground_control.moc"
