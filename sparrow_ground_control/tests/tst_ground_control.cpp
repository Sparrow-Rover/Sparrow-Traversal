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
  void routeTooLargeForWindowIsAnError() {
    QTemporaryDir d;
    Backend b; QString err;
    // 2400 x 2400 cells with a corner-to-corner route needs more than the 1536^2 planning-window cap
    QVERIFY2(b.openTerrain(makeGrid(d, 2400, 5.0, false), &err), qPrintable(err));
    b.setAutoPlan(false);
    b.setRover(20, 20); b.addWaypoint(11900, 11900);
    const RouteView r = b.planBlocking();
    QVERIFY(!r.valid);
    QVERIFY2(r.fatal.contains("planning window"), qPrintable(r.fatal));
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
  void autoPlanRunsOnWorkerAndDeliversResult() {
    QTemporaryDir d;
    Backend b; QString err;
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
