#include "chart_item.h"
#include <QHoverEvent>
#include <QPainter>
#include <algorithm>
#include <cmath>

ChartItem::ChartItem(QQuickItem* parent) : QQuickPaintedItem(parent) { setAcceptHoverEvents(true); setAntialiasing(true); }

void ChartItem::setBackend(Backend* b) {
  b_ = b;
  if (b_) { connect(b_, &Backend::routeChanged, this, [this] { update(); }); connect(b_, &Backend::viewNeedsRedraw, this, [this] { update(); }); }
  emit backendChanged();
}

void ChartItem::paint(QPainter* p) {
  const double w = width(), h = height();
  p->fillRect(boundingRect(), QColor("#0b0f14"));
  p->setPen(QColor("#697786"));
  QFont f = p->font(); f.setPixelSize(11); p->setFont(f);
  if (!b_ || !b_->route().valid || b_->route().samples.isEmpty()) { p->drawText(boundingRect(), Qt::AlignCenter, "plan a route to see this"); return; }
  const RouteView& R = b_->route();
  const auto& S = R.samples;
  const double xmax = std::max(1e-9, xOf(S.last()));
  double ymin = 1e300, ymax = -1e300;
  const bool bat = kind_ == "battery";
  if (bat) { ymin = 0; ymax = R.capWh > 0 ? R.capWh : 330; }
  else if (zeroBased()) { ymin = 0; for (const Sample& s : S) ymax = std::max(ymax, yOf(s)); ymax = std::max(1.0, ymax * 1.1); }
  else { for (const Sample& s : S) { ymin = std::min(ymin, yOf(s)); ymax = std::max(ymax, yOf(s)); } const double pad = std::max(1.0, (ymax - ymin) * 0.1); ymin -= pad; ymax += pad; }
  auto X = [&](double v) { return kL + v / xmax * (w - kL - kR); };
  auto Y = [&](double v) { return h - kB - (v - ymin) / (ymax - ymin) * (h - kB - kT); };
  p->setPen(QColor("#1c2530"));
  for (int i = 0; i <= 4; ++i) {
    const double v = ymin + (ymax - ymin) * i / 4, y = Y(v);
    p->drawLine(QPointF(kL, y), QPointF(w - kR, y));
    p->setPen(QColor("#697786")); p->drawText(QRectF(0, y - 8, kL - 4, 16), Qt::AlignRight | Qt::AlignVCenter, yLabel(v)); p->setPen(QColor("#1c2530"));
  }
  p->setPen(QColor("#697786"));
  for (int i = 0; i <= 4; ++i) { const double v = xmax * i / 4, x = std::min(w - 24, std::max(double(kL), X(v))); p->drawText(QRectF(x - 30, h - kB + 3, 60, 14), Qt::AlignHCenter, xLabel(v)); }
  const QVector<double>& bounds = timeAxis() ? R.boundsT : R.boundsD;
  p->setPen(QPen(QColor("#33414f"), 1, Qt::DashLine));
  for (int i = 0; i + 1 < bounds.size(); ++i) p->drawLine(QPointF(X(bounds[i]), kT), QPointF(X(bounds[i]), h - kB));
  if (bat && R.floorWh > 0) {
    p->setPen(QPen(QColor("#e5534b"), 1, Qt::DashLine)); p->drawLine(QPointF(kL, Y(R.floorWh)), QPointF(w - kR, Y(R.floorWh)));
    p->setPen(QColor("#e5534b")); p->drawText(QPointF(kL + 4, Y(R.floorWh) - 4), "battery floor");
  }
  QPolygonF line;
  for (const Sample& s : S) line << QPointF(X(xOf(s)), Y(yOf(s)));
  const QColor ink = bat ? QColor("#4c9aff") : kind_ == "used" ? QColor("#22d3ee") : kind_ == "power" ? QColor("#fbbf24") : QColor("#a78bfa");  // one categorical hue per chart; status colours are reserved
  QPolygonF area = line; area << QPointF(X(xOf(S.last())), h - kB) << QPointF(X(xOf(S.first())), h - kB);
  QColor fill = ink; fill.setAlpha(34); p->setPen(Qt::NoPen); p->setBrush(fill); p->drawPolygon(area);
  p->setPen(QPen(ink, 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->setBrush(Qt::NoBrush); p->drawPolyline(line);
  const int hs = b_->hoverSample();
  if (hs >= 0 && hs < S.size()) {
    const Sample& s = S[hs]; const double x = X(xOf(s)), y = Y(yOf(s));
    p->setPen(QColor(255, 255, 255, 140)); p->drawLine(QPointF(x, kT), QPointF(x, h - kB));
    p->setBrush(ink); p->setPen(QPen(QColor("#12181f"), 2)); p->drawEllipse(QPointF(x, y), 5, 5);
    p->setPen(QColor("#e8eef4"));
    p->drawText(QRectF(x > w / 2 ? x - 186 : x + 6, kT, 180, 14), x > w / 2 ? Qt::AlignRight : Qt::AlignLeft, xLabel(xOf(s)) + "   " + yLabel(yOf(s)));
  }
}

void ChartItem::hoverMoveEvent(QHoverEvent* e) {
  if (!b_ || !b_->route().valid || b_->route().samples.isEmpty()) return;
  const auto& S = b_->route().samples;
  const double xmax = std::max(1e-9, xOf(S.last())), f = std::min(1.0, std::max(0.0, (e->position().x() - kL) / (width() - kL - kR))), target = f * xmax;
  int best = 0; double bd = 1e300;
  for (int i = 0; i < S.size(); ++i) { const double d = std::fabs(xOf(S[i]) - target); if (d < bd) { bd = d; best = i; } }
  b_->setHoverSample(best);
}
void ChartItem::hoverLeaveEvent(QHoverEvent*) { if (b_) b_->setHoverSample(-1); }
