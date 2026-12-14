// SPARROW Ground Control (Qt 6 / QML). The app only REQUESTS plans, motion and stop; it is not a safety function.
#include <QCommandLineParser>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QTimer>
#include "backend.h"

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
  cli.addOption(gridOpt); cli.addOption(shotOpt);
  cli.process(app);
  const QString gridPath = cli.value(gridOpt);
  if (gridPath.isEmpty()) { qCritical("usage: sparrow_ground_control --grid terrain.spgrid"); return 2; }

  Backend backend;
  QString err;
  if (!backend.openTerrain(gridPath, &err)) { qCritical("%s", qPrintable(err)); return 1; }
  backend.startOverviews();

  QQmlApplicationEngine engine;
  engine.rootContext()->setContextProperty("app", &backend);
  QObject::connect(&engine, &QQmlApplicationEngine::objectCreationFailed, &app, [] { QCoreApplication::exit(3); }, Qt::QueuedConnection);
  engine.loadFromModule("SparrowGC", "Main");

  if (cli.isSet(shotOpt)) {
    const QString out = cli.value(shotOpt);
    QTimer::singleShot(300, [&] {  // demo scenario: rover in the south-west, three waypoints through the ridge gap
      const double W = backend.terrain().widthM(), H = backend.terrain().heightM();
      backend.setRover(W * 0.08, H * 0.08);
      backend.addWaypoint(W * 0.3, H * 0.2);
      backend.addWaypoint(W * 0.5, H * 0.5);
      backend.addWaypoint(W * 0.85, H * 0.8);
      backend.planNow();
    });
    QTimer::singleShot(4000, [&] {
      auto* win = qobject_cast<QQuickWindow*>(engine.rootObjects().value(0));
      if (!win) { qCritical("no window"); QCoreApplication::exit(4); return; }
      const QImage img = win->grabWindow();
      if (img.isNull() || !img.save(out)) { qCritical("could not save %s", qPrintable(out)); QCoreApplication::exit(5); return; }
      qInfo("saved %s (%dx%d)", qPrintable(out), img.width(), img.height());
      QCoreApplication::exit(0);
    });
  }
  return app.exec();
}
