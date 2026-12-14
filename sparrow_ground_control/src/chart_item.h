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
  double xOf(const Sample& s) const { return kind_ == "battery" ? s.t : s.d; }
  double yOf(const Sample& s) const { return kind_ == "battery" ? s.wh : s.z; }
  QString xLabel(double v) const { return kind_ == "battery" ? b_->fmtTime(v) : b_->fmtDist(v); }
  QString yLabel(double v) const { return QString::number(v, 'f', 0) + (kind_ == "battery" ? " Wh" : " m"); }
  Backend* b_ = nullptr;
  QString kind_ = "elevation";
  static constexpr int kL = 46, kR = 8, kT = 8, kB = 20;
};
