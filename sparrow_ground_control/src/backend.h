// backend.h - application model: waypoints, settings, planning (on a worker thread), results. UI-agnostic.
#pragma once
#include <QFutureWatcher>
#include <QJsonObject>
#include <QObject>
#include <QPointF>
#include <QTimer>
#include <QVariantList>
#include <QVariantMap>
#include <QVector>
#include <atomic>
#include <memory>
#include <thread>
#include "rover_link.h"
#include "terrain_source.h"

struct Sample { double d = 0, t = 0, z = 0, wh = 0, slope = 0, x = 0, y = 0; int leg = 0; double used = 0, pw = 0; };  // used = Wh drawn since start, pw = mean power draw (W)
struct LegView {
  bool ok = false;
  QString reject, message;
  QVector<QPointF> path;
  double dist = 0, time = 0, maxSlope = 0, batStart = 0, batEnd = 0, batMin = 0, planMs = 0;
  int curvViolations = 0;
  qint64 expanded = 0;
};
// What the search did on one leg, for the replay: every expanded cell (world metres) in order, plus parent links.
struct TraceLeg {
  QVector<float> x, y;
  QVector<qint32> parent;   // index into x/y of the node this one was reached from; -1 = start
  bool truncated = false;   // the recorder hit its cap; later expansions are not shown
  qint64 expanded = 0;      // true expansion count (can exceed x.size() when truncated)
  double cell = 5.0;        // planner cell size in metres (for drawing)
};
struct PlanOutput {
  QByteArray json;
  QVector<TraceLeg> traces;
  double planCellM = 0;
  int decimation = 1;
  std::vector<int> order;  // waypoint visiting order chosen by the optimiser (empty = as given)
  double orderMs = 0;
  QByteArray altJson;  // the same route planned in the order the user placed the points (only when the optimiser changed the order)
};

struct RouteView {
  bool valid = false, ok = false, sun = false;
  double planCellM = 0;
  QVector<TraceLeg> traces;
  int failedLeg = -1;
  QString mode;
  double dist = 0, time = 0, endWh = 0, minWh = 0, floorWh = 0, capWh = 0, planMs = 0;
  QVector<LegView> legs;
  QVector<Sample> samples;
  QVector<double> boundsD, boundsT;  // cumulative distance / time at the end of each OK leg
  QString fatal;
};

// Turn a sparrow-route-1 JSON object (what the core planner emits and what Export writes) into a RouteView.
// Both live plans and imported files take this path, so they cannot disagree.
RouteView parseRoute(const QJsonObject& o, QString* err = nullptr);

std::size_t autoNodeCeiling();  // labels that fit in half the machine RAM

class Backend : public QObject {
  Q_OBJECT
  Q_PROPERTY(QString mode READ mode WRITE setMode NOTIFY settingsChanged)
  Q_PROPERTY(bool sunlight READ sunlight WRITE setSunlight NOTIFY settingsChanged)
  Q_PROPERTY(double batteryWh READ batteryWh WRITE setBatteryWh NOTIFY settingsChanged)
  Q_PROPERTY(double climbDeg READ climbDeg WRITE setClimbDeg NOTIFY settingsChanged)
  Q_PROPERTY(int sunOffset READ sunOffset WRITE setSunOffset NOTIFY settingsChanged)
  Q_PROPERTY(QString orderMode READ orderMode WRITE setOrderMode NOTIFY settingsChanged)
  Q_PROPERTY(bool autoPlan READ autoPlan WRITE setAutoPlan NOTIFY settingsChanged)
  Q_PROPERTY(double nodeLimitM READ nodeLimitM WRITE setNodeLimitM NOTIFY settingsChanged)
  Q_PROPERTY(bool showAlt READ showAlt WRITE setShowAlt NOTIFY settingsChanged)
  Q_PROPERTY(QVariantMap orderInfo READ orderInfo NOTIFY routeChanged)
  Q_PROPERTY(bool contours READ contours WRITE setContours NOTIFY settingsChanged)
  Q_PROPERTY(bool hasImage READ hasImage NOTIFY terrainChanged)
  Q_PROPERTY(int mapStyle READ mapStyle WRITE setMapStyle NOTIFY settingsChanged)
  Q_PROPERTY(bool showSteep READ showSteep WRITE setShowSteep NOTIFY settingsChanged)
  Q_PROPERTY(QString tool READ tool WRITE setTool NOTIFY toolChanged)
  Q_PROPERTY(QString planState READ planState NOTIFY planStateChanged)
  Q_PROPERTY(QString planStateKind READ planStateKind NOTIFY planStateChanged)  // ok / warn / bad / idle
  Q_PROPERTY(QString linkText READ linkText NOTIFY linkChanged)
  Q_PROPERTY(bool linkConnected READ linkConnected NOTIFY linkChanged)
  Q_PROPERTY(QVariantMap summary READ summary NOTIFY routeChanged)
  Q_PROPERTY(QVariantList legs READ legs NOTIFY routeChanged)
  Q_PROPERTY(QVariantList waypoints READ waypoints NOTIFY waypointsChanged)
  Q_PROPERTY(QString alerts READ alerts NOTIFY routeChanged)
  Q_PROPERTY(bool hasRoute READ hasRoute NOTIFY routeChanged)
  Q_PROPERTY(bool terrainReady READ terrainReady NOTIFY terrainChanged)
  Q_PROPERTY(double overviewProgress READ overviewProgress NOTIFY terrainChanged)
  Q_PROPERTY(QString terrainInfo READ terrainInfo NOTIFY terrainChanged)
  Q_PROPERTY(bool searchVisible READ searchVisible WRITE setSearchVisible NOTIFY playbackChanged)
  Q_PROPERTY(bool playing READ playing NOTIFY playbackChanged)
  Q_PROPERTY(double playPos READ playPos WRITE setPlayPos NOTIFY playbackChanged)
  Q_PROPERTY(double playTotal READ playTotal NOTIFY playbackChanged)
  Q_PROPERTY(double playSpeed READ playSpeed WRITE setPlaySpeed NOTIFY playbackChanged)
  Q_PROPERTY(bool hasTrace READ hasTrace NOTIFY playbackChanged)
  Q_PROPERTY(QString traceInfo READ traceInfo NOTIFY playbackChanged)
  Q_PROPERTY(bool hasRover READ hasRover NOTIFY waypointsChanged)
  Q_PROPERTY(QString roverText READ roverText NOTIFY waypointsChanged)

 public:
  // The planning worker: pure function of (terrain, request). Public so tests and tools can call it directly.
  static PlanOutput runPlan(const TerrainSource* t, const QJsonObject& req, bool recordTrace = true);
  explicit Backend(QObject* parent = nullptr);
  ~Backend() override;

  bool openTerrain(const QString& path, QString* err);
  TerrainSource& terrain() { return *terrain_; }
  const TerrainSource& terrain() const { return *terrain_; }
  void setLink(std::unique_ptr<IRoverLink> l);

  // properties
  QString mode() const { return mode_; }
  bool sunlight() const { return sunlight_; }
  double batteryWh() const { return batteryWh_; }
  double climbDeg() const { return climbDeg_; }
  int sunOffset() const { return sunOffset_; }
  QByteArray requestJson() const { bool ok; QString e; return buildRequest(ok, e); }
  bool autoPlan() const { return autoPlan_; }
  QString orderMode() const { return orderMode_; }
  void setOrderMode(const QString& m);
  void setPlanWindowCells(long long n) { windowCells_ = n; }  // planner window cap in cells (TBD placeholder; tests lower it)
  QVariantMap orderInfo() const;
  int legOfWaypoint(int w) const { for (int i = 0; i < visitOrder_.size(); ++i) if (visitOrder_[i] == w) return i; return w; }
  int waypointOfLeg(int leg) const { return leg >= 0 && leg < visitOrder_.size() ? visitOrder_[leg] : leg; }
  bool waypointFailed(int w) const { return failedLeg() >= 0 && legOfWaypoint(w) == failedLeg(); }
  const RouteView& altRoute() const { return altRoute_; }
  bool showAlt() const { return showAlt_; }
  void setShowAlt(bool v) { if (v == showAlt_) return; showAlt_ = v; emit settingsChanged(); emit viewNeedsRedraw(); }
  double nodeLimitM() const { return nodeLimitM_; }
  void setNodeLimitM(double v) { v = std::max(0.0, v); if (v == nodeLimitM_) return; nodeLimitM_ = v; emit settingsChanged(); changed(); }
  bool contours() const { return contours_; }
  void setContours(bool v) { if (v == contours_) return; contours_ = v; emit settingsChanged(); }
  bool hasImage() const { return terrain_->hasImage(); }
  bool openImage(const QString& path, QString* err = nullptr) { return terrain_->openImage(path, err); }
  int mapStyle() const { return mapStyle_; }
  void setMapStyle(int s) { s = std::min(2, std::max(0, s)); if (s == mapStyle_) return; mapStyle_ = s; emit settingsChanged(); }
  bool showSteep() const { return showSteep_; }
  QString tool() const { return tool_; }
  QString planState() const { return planState_; }
  QString planStateKind() const { return planKind_; }
  QString linkText() const;
  bool linkConnected() const { return link_ && link_->connected(); }
  QVariantMap summary() const;
  qint64 expandedTotal() const;
  QVariantList legs() const;
  QVariantList waypoints() const;
  QString alerts() const;
  bool hasRoute() const { return route_.valid; }
  bool terrainReady() const { return terrain_->overviewsReady(); }
  double overviewProgress() const { return progress_.load(); }
  QString terrainInfo() const;
  bool hasRover() const { return hasRover_; }
  QString roverText() const;
  bool searchVisible() const { return searchVisible_; }
  bool playing() const { return playing_; }
  double playPos() const { return playPos_; }
  double playTotal() const;
  double playSpeed() const { return playSpeed_; }
  bool hasTrace() const { return route_.valid && playTotal() > 0; }
  QString traceInfo() const;
  void setSearchVisible(bool v);
  void setPlayPos(double v);
  void setPlaySpeed(double v);
  void setMode(const QString& m);
  void setSunlight(bool v);
  void setBatteryWh(double v);
  void setClimbDeg(double v);
  void setSunOffset(int v);
  void setAutoPlan(bool v);
  void setShowSteep(bool v);
  void setTool(const QString& t);

  // for the map / chart items
  const RouteView& route() const { return route_; }
  const QVector<QPointF>& wps() const { return wps_; }
  QPointF rover() const { return rover_; }
  const QVector<QVector<double>>& keepouts() const { return keeps_; }
  int hoverSample() const { return hover_; }
  int routeSerial() const { return serial_; }
  double steepLimitDeg() const { return climbDeg_; }
  // replay: per-leg slice of the trace that is currently visible, and whether each leg's search has finished
  int traceShown(int leg) const;  // number of recorded expansions of `leg` visible at the current play position
  bool legSearchDone(int leg) const;
  int activeLeg() const;          // leg whose search is currently replaying, -1 if none
  int failedLeg() const { return route_.valid && !route_.ok ? route_.failedLeg : -1; }

  // synchronous planning for tests / CLI (same code path as the worker)
  RouteView planBlocking();

 public slots:
  void addWaypoint(double x, double y);
  void moveWaypoint(int i, double x, double y);  // no replan: call commitMove() when the drag ends
  void commitMove();
  void removeWaypoint(int i);
  void clearWaypoints();
  void setRover(double x, double y);
  void addKeepout(double x0, double y0, double x1, double y1);
  void clearKeepouts();
  void planNow();
  void requestStop();
  bool exportPlan(const QString& path);  // ".csv" suffix writes the sample table, anything else the route JSON
  bool exportCsv(const QString& path);
  bool importPlan(const QString& path);
  void setHoverSample(int i);
  QString fmtDist(double m) const;
  QString fmtTime(double s) const;
  void startOverviews();
  void togglePlay();
  void restartSearch();
  void skipSearch();

 signals:
  void settingsChanged();
  void toolChanged();
  void planStateChanged();
  void linkChanged();
  void routeChanged();
  void waypointsChanged();
  void terrainChanged();
  void viewNeedsRedraw();
  void playbackChanged();
  void toast(const QString& message, bool bad);

 private:
  struct Job;
  QByteArray buildRequest(bool& ok, QString& err) const;
  void startPlan();
  void changed();
  void setPlanState(const QString& s, const QString& kind);
  void applyResult(const RouteView& rv);

  std::unique_ptr<TerrainSource> terrain_;
  std::unique_ptr<IRoverLink> link_;
  QString mode_ = "fastest";
  bool sunlight_ = false, autoPlan_ = false, showSteep_ = true, climbTouched_ = false;
  double batteryWh_ = 330.0, climbDeg_ = 25.0;
  int sunOffset_ = 0;
  QString tool_ = "pan";  // nothing is placed until the user picks the waypoint (or rover) tool
  QVector<QPointF> wps_;
  QPointF rover_;
  bool hasRover_ = false;
  QVector<QVector<double>> keeps_;
  RouteView route_;
  int hover_ = -1;
  int serial_ = 0;
  QByteArray lastJson_;
  QString planState_ = "idle", planKind_ = "idle";
  int mapStyle_ = 0;
  long long windowCells_ = 4096LL * 4096LL;
  double nodeLimitM_ = 0.0;
  QVector<int> visitOrder_;   // leg i goes to waypoint visitOrder_[i] (0-based). Waypoint NUMBERS never change.
  RouteView altRoute_;        // the as-placed route, for comparison with the fastest order
  bool orderApplied_ = false, showAlt_ = true;  // millions of search labels; 0 = automatic (half of RAM)
  bool contours_ = false;
  QString orderMode_ = "given";
  QTimer* debounce_;
  QFutureWatcher<PlanOutput>* watcher_;
  QTimer* playTimer_;
  bool searchVisible_ = true, playing_ = false;
  double playPos_ = 0, playSpeed_ = 1.0;
  int seq_ = 0, runningSeq_ = 0;
  bool pending_ = false;
  std::atomic<double> progress_{0};
  std::atomic<bool> cancelOverview_{false};
  std::thread overviewThread_;
};
