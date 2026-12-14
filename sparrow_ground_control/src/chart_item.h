// chart_item.h - elevation-vs-distance and projected-battery-vs-time charts; hovering moves a marker on the map.
#pragma once
#include <QQuickPaintedItem>
#include <QtQml/qqmlregistration.h>
#include "backend.h"

class ChartItem : public QQuickPaintedItem {
  Q_OBJECT
  QML_ELEMENT
  Q_PROPERTY(Backend* backend READ backend WRITE setBackend NOTIFY backendChanged)
  Q_PROPERTY(QString kind READ kind WRITE setKind NOTIFY kindChanged)  // "elevation" | "battery"
 public:
  explicit ChartItem(QQuickItem* parent = nullptr);
  void paint(QPainter* p) override;
  Backend* backend() const { return b_; }
  void setBackend(Backend* b);
  QString kind() const { return kind_; }
  void setKind(const QString& k) { kind_ = k; emit kindChanged(); update(); }
 signals:
  void backendChanged();
  void kindChanged();
 protected:
  void hoverMoveEvent(QHoverEvent* e) override;
  void hoverLeaveEvent(QHoverEvent* e) override;
 private:
  bool timeAxis() const { return kind_ == "battery"; }
  bool zeroBased() const { return kind_ != "elevation"; }
  double xOf(const Sample& s) const { return timeAxis() ? s.t : s.d; }
  double yOf(const Sample& s) const { return kind_ == "battery" ? s.wh : kind_ == "used" ? s.used : kind_ == "power" ? s.pw : s.z; }
  QString xLabel(double v) const { return timeAxis() ? b_->fmtTime(v) : b_->fmtDist(v); }
  QString yLabel(double v) const { return QString::number(v, 'f', 0) + (kind_ == "battery" || kind_ == "used" ? " Wh" : kind_ == "power" ? " W" : " m"); }
  Backend* b_ = nullptr;
  QString kind_ = "elevation";
  static constexpr int kL = 46, kR = 8, kT = 8, kB = 20;
};
