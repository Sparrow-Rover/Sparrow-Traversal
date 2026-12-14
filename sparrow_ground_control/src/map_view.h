// map_view.h - the interactive map (QQuickPaintedItem). Terrain is rendered on a worker thread from the memory-mapped
// source; while a fresh image is being made the previous one is drawn transformed, so panning never blocks.
#pragma once
#include <QFutureWatcher>
#include <QImage>
#include <QPainter>
#include <QQuickPaintedItem>
#include <QQuickWindow>
#include <QtQml/qqmlregistration.h>
#include "backend.h"

class MapViewItem : public QQuickPaintedItem {
  Q_OBJECT
  QML_NAMED_ELEMENT(MapView)
  Q_PROPERTY(Backend* backend READ backend WRITE setBackend NOTIFY backendChanged)
 public:
  explicit MapViewItem(QQuickItem* parent = nullptr);
  ~MapViewItem() override;  // waits for an in-flight render: it reads the memory-mapped terrain
  void paint(QPainter* p) override;
  Backend* backend() const { return b_; }
  void setBackend(Backend* b);
  Q_INVOKABLE void fit();
  Q_INVOKABLE void zoomBy(double factor);
  MapView view() const { return v_; }
  void setView(const MapView& v) { v_ = v; requestRender(); update(); }

 signals:
  void backendChanged();
  void hoverInfo(const QString& text);

 protected:
  void geometryChange(const QRectF& n, const QRectF& o) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void hoverMoveEvent(QHoverEvent* e) override;
  void applyToolCursor();
  void wheelEvent(QWheelEvent* e) override;

 private:
  QPointF w2s(double x, double y, const MapView& v) const { return {(x - v.vx) * v.s, height() - (y - v.vy) * v.s}; }
  QPointF s2w(const QPointF& p) const { return {p.x() / v_.s + v_.vx, (height() - p.y()) / v_.s + v_.vy}; }
  int hitWaypoint(const QPointF& p) const;
  void requestRender();
  void startRender();
  void describe(const QPointF& screen);
  void drawSearch(QPainter* p);
  void drawScaleBar(QPainter* p);
  // incremental cache of the search replay (points are plotted once; only re-plotted when the view or route changes)
  QImage explImg_;
  double renderedDpr_ = 1.0;
  double dpr_() const { return window() ? std::min(2.0, std::max(1.0, window()->effectiveDevicePixelRatio())) : 1.0; }
  MapView explView_;
  int explSerial_ = -1;
  QVector<int> explCount_;

  Backend* b_ = nullptr;
  MapView v_;
  bool fitted_ = false;
  QImage img_;
  MapView imgView_, renderedView_;
  QFutureWatcher<QImage>* watcher_;
  bool renderQueued_ = false;
  enum class Drag { None, Pan, Waypoint, Keepout, Click } drag_ = Drag::None;
  QPointF dragStart_;
  MapView dragView_;
  int dragIndex_ = -1;
  double ko_[4] = {0, 0, 0, 0};
};
