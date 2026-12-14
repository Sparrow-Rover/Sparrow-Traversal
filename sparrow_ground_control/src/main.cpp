// SPARROW Ground Control (Qt 6 / QML). The app only REQUESTS plans, motion and stop; it is not a safety function.
#include <QCommandLineParser>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QTimer>
#include "backend.h"
#include <QFile>
#include "map_view.h"

int main(int argc, char** argv) {
  // --screenshot renders with the software scene graph so it works headless (CI, no GPU)
  for (int i = 1; i < argc; ++i)
    if (QString(argv[i]).startsWith("--screenshot")) { qputenv("QT_QUICK_BACKEND", "software"); if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen"); }
  QGuiApplication app(argc, argv);
  app.setApplicationName("SPARROW Ground Control");
  QQuickStyle::setStyle("Basic");  // custom-styled controls need a non-native style; also identical on every OS
  QCommandLineParser cli;
  cli.addHelpOption();
  QCommandLineOption gridOpt("grid", "SPGRID01 terrain file", "file");
  QCommandLineOption shotOpt("screenshot", "plan a demo route, save a PNG and exit (self-test)", "png");
  QCommandLineOption frameOpt("search-frame", "with --screenshot: freeze the search replay at this fraction 0..1 (default: finished)", "f");
  QCommandLineOption zoomOpt("shot-zoom", "with --screenshot: view window width in metres around the rover (default: fit all)", "m");
  QCommandLineOption offsOpt("shot-offsets", "with --screenshot on a big map: waypoint offsets from the rover in metres, \"dx,dy;dx,dy\"", "list");
  QCommandLineOption styleOpt("map-style", "map layer: 0 relief, 1 elevation, 2 slope", "n");
  cli.addOption(styleOpt);
  QCommandLineOption imageOpt("image", "SPIMG001 shaded-relief image (default: <grid>_hillshade.spimg if present)", "file");
  cli.addOption(imageOpt);
  QCommandLineOption ordOpt("fastest-order", "plan with the Fastest visiting order");
  cli.addOption(ordOpt);
  QCommandLineOption repOpt("report", "with --screenshot: also write the PDF report here", "file");
  cli.addOption(repOpt);
  QCommandLineOption contOpt("contours", "draw contour lines");
  cli.addOption(contOpt);
  cli.addOption(gridOpt); cli.addOption(shotOpt); cli.addOption(frameOpt); cli.addOption(zoomOpt); cli.addOption(offsOpt);
  cli.process(app);
  QString gridPath = cli.value(gridOpt);
  if (gridPath.isEmpty())  // no --grid: use the full LOLA map if it was converted (run from the repo root), not the tiny demo
    for (const QString& cand : {QStringLiteral("geotiffs/ldem_87s_5mpp.spgrid"), QStringLiteral("../geotiffs/ldem_87s_5mpp.spgrid")})
      if (QFile::exists(cand)) { gridPath = cand; break; }
  if (gridPath.isEmpty()) { qCritical("usage: sparrow_ground_control --grid terrain.spgrid"); return 2; }

  Backend backend;
  QString err;
  if (!backend.openTerrain(gridPath, &err)) { qCritical("%s", qPrintable(err)); return 1; }
  if (cli.isSet(imageOpt)) { QString ie; if (!backend.openImage(cli.value(imageOpt), &ie)) qWarning("image ignored: %s", qPrintable(ie)); }
  if (cli.isSet(contOpt)) backend.setContours(true);
  if (cli.isSet(ordOpt)) backend.setOrderMode("fastest");
  backend.startOverviews();
  if (cli.isSet(styleOpt)) backend.setMapStyle(cli.value(styleOpt).toInt());

  QQmlApplicationEngine engine;
  engine.rootContext()->setContextProperty("app", &backend);
  QObject::connect(&engine, &QQmlApplicationEngine::objectCreationFailed, &app, [] { QCoreApplication::exit(3); }, Qt::QueuedConnection);
  engine.loadFromModule("SparrowGC", "Main");

  if (cli.isSet(shotOpt)) {
    const QString out = cli.value(shotOpt);
    const bool frameSet = cli.isSet(frameOpt);
    const double frame = cli.value(frameOpt).toDouble();
    const double zoomM = cli.value(zoomOpt).toDouble();
    const QString offs = cli.value(offsOpt);
    auto* poll = new QTimer(&app);
    auto* state = new int(0);  // 0 = waiting to start, 1 = waiting for the plan, 2 = settling before grab
    QTimer::singleShot(600, &app, [&, poll, state, out, frameSet, frame, zoomM, offs] {
      const double W = backend.terrain().widthM(), H = backend.terrain().heightM();
      QPointF c(backend.rover());
      if (W > 20000 && !offs.isEmpty()) {
        for (const QString& pr : offs.split(';')) { const QStringList xy = pr.split(','); if (xy.size() == 2) backend.addWaypoint(c.x() + xy[0].toDouble(), c.y() + xy[1].toDouble()); }
      } else if (W > 20000) {  // the real map: a route a few km around the rover
        backend.addWaypoint(c.x() - 700, c.y() + 700); backend.addWaypoint(c.x() - 1300, c.y() + 1700); backend.addWaypoint(c.x() - 700, c.y() + 2600);
      } else {          // small demo map: three waypoints through the ridge gap
        backend.setRover(W * 0.08, H * 0.08); c = backend.rover();
        backend.addWaypoint(W * 0.3, H * 0.2); backend.addWaypoint(W * 0.5, H * 0.5); backend.addWaypoint(W * 0.85, H * 0.8);
      }
      if (auto* mv = engine.rootObjects().value(0)->findChild<MapViewItem*>(); mv && (zoomM > 0 || W > 20000)) {
        const double zm = zoomM > 0 ? zoomM : 5000.0, sc = mv->width() / zm;
        const QPointF mid = backend.wps().isEmpty() ? c : QPointF(c.x() - 700, c.y() + 1300);
        MapView v; v.s = sc; v.vx = mid.x() - mv->width() / sc / 2; v.vy = mid.y() - mv->height() / sc / 2;
        mv->setView(v);
      }
      backend.planNow();
      *state = 1;
      poll->start(250);
    });
    int* ticks = new int(0);
    QObject::connect(poll, &QTimer::timeout, &app, [&, state, ticks, out, frameSet, frame, poll] {
      if (++*ticks > 240) { qCritical("timed out waiting for the plan"); QCoreApplication::exit(6); return; }
      if (*state == 1 && backend.hasRoute()) {
        *state = 2; *ticks = 0;
        if (frameSet) { backend.setSearchVisible(true); backend.skipSearch(); backend.setPlayPos(frame * backend.playTotal()); } else backend.skipSearch();
        return;
      }
      if (*state == 2 && *ticks >= 16) {  // let the renderer settle (a 2x display renders 4x the pixels)
        poll->stop();
        auto* win = qobject_cast<QQuickWindow*>(engine.rootObjects().value(0));
        if (!win) { qCritical("no window"); QCoreApplication::exit(4); return; }
        if (cli.isSet(repOpt) && !backend.exportPlan(cli.value(repOpt))) { qCritical("report failed"); QCoreApplication::exit(7); return; }
        const QImage img = win->grabWindow();
        if (img.isNull() || !img.save(out)) { qCritical("could not save %s", qPrintable(out)); QCoreApplication::exit(5); return; }
        qInfo("saved %s (%dx%d)  route ok=%d  expanded=%s", qPrintable(out), img.width(), img.height(), backend.route().ok, qPrintable(backend.summary().value("expanded").toString()));
        QCoreApplication::exit(0);
      }
    });
  }
  return app.exec();
}
