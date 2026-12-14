#include "map_view.h"
#include <QCursor>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <QtConcurrent>
#include <cmath>

static const QColor kLegColors[] = {QColor("#4aa3ff"), QColor("#46c37b"), QColor("#f0b34a"), QColor("#c07bff"), QColor("#ff7ab8"), QColor("#3fd0d0")};

MapViewItem::MapViewItem(QQuickItem* parent) : QQuickPaintedItem(parent), watcher_(new QFutureWatcher<QImage>(this)) {
  setAcceptedMouseButtons(Qt::AllButtons);
  setAcceptHoverEvents(true);
  setAntialiasing(true);
  connect(watcher_, &QFutureWatcher<QImage>::finished, this, [this] {
    img_ = watcher_->result();
    imgView_ = renderedView_;
    update();
    if (renderQueued_) { renderQueued_ = false; startRender(); }
  });
}

MapViewItem::~MapViewItem() { renderQueued_ = false; watcher_->disconnect(this); watcher_->waitForFinished(); }

void MapViewItem::setBackend(Backend* b) {
  if (b_ == b) return;
  b_ = b;
  if (b_) {
    connect(b_, &Backend::viewNeedsRedraw, this, [this] { update(); });
    connect(b_, &Backend::settingsChanged, this, [this] { requestRender(); update(); });
    connect(b_, &Backend::terrainChanged, this, [this] { if (b_->terrainReady()) requestRender(); });
  }
  emit backendChanged();
  fitted_ = false;
  geometryChange(QRectF(), boundingRect());
}

void MapViewItem::fit() {
  if (!b_ || !b_->terrain().isOpen() || width() < 2 || height() < 2) return;
  v_ = b_->terrain().fit(int(width()), int(height()));
  fitted_ = true;
  requestRender(); update();
}
void MapViewItem::zoomBy(double f) {
  const QPointF c(width() / 2, height() / 2), w = s2w(c);
  v_.s = std::min(60.0, std::max(1e-3, v_.s * f));
  v_.vx = w.x() - c.x() / v_.s; v_.vy = w.y() - (height() - c.y()) / v_.s;
  requestRender(); update();
}
void MapViewItem::geometryChange(const QRectF& n, const QRectF& o) {
  QQuickPaintedItem::geometryChange(n, o);
  if (!fitted_) fit(); else requestRender();
}

void MapViewItem::requestRender() {
  if (!b_ || !b_->terrain().isOpen() || width() < 2) return;
  if (watcher_->isRunning()) { renderQueued_ = true; return; }
  startRender();
}
void MapViewItem::startRender() {
  const TerrainSource* t = &b_->terrain();
  const MapView v = v_;
  const int w = int(width()), h = int(height());
  const double steep = b_->showSteep() ? b_->steepLimitDeg() : 0.0;
  renderedView_ = v;
  watcher_->setFuture(QtConcurrent::run([t, v, w, h, steep] { return t->render(v, w, h, steep); }));
}

void MapViewItem::paint(QPainter* p) {
  p->fillRect(boundingRect(), QColor("#0b0f14"));
  if (!b_ || !b_->terrain().isOpen()) return;
  p->setRenderHint(QPainter::Antialiasing, true);
  if (!img_.isNull()) {  // draw the last rendered image, transformed to the current view while a new one is made
    const double k = v_.s / imgView_.s;
    const QPointF tl = w2s(imgView_.vx, imgView_.vy + img_.height() / imgView_.s, v_);
    p->setRenderHint(QPainter::SmoothPixmapTransform, k < 4);
    p->drawImage(QRectF(tl.x(), tl.y(), img_.width() * k, img_.height() * k), img_);
  }
  const TerrainSource& t = b_->terrain();
  const QPointF a = w2s(t.originX() - t.cell() / 2, t.originY() - t.cell() / 2, v_), c = w2s(t.originX() + (t.w() - 0.5) * t.cell(), t.originY() + (t.h() - 0.5) * t.cell(), v_);
  p->setPen(QPen(QColor("#3a4756"), 1)); p->setBrush(Qt::NoBrush); p->drawRect(QRectF(a, c).normalized());
  // keep-outs
  for (const auto& k : b_->keepouts()) {
    const QRectF r(w2s(std::min(k[0], k[2]), std::max(k[1], k[3]), v_), w2s(std::max(k[0], k[2]), std::min(k[1], k[3]), v_));
    p->setPen(QColor("#f0b34a")); p->setBrush(QColor(240, 179, 74, 90)); p->drawRect(r);
  }
  if (drag_ == Drag::Keepout) {
    const QRectF r(w2s(std::min(ko_[0], ko_[2]), std::max(ko_[1], ko_[3]), v_), w2s(std::max(ko_[0], ko_[2]), std::min(ko_[1], ko_[3]), v_));
    p->setPen(QColor("#f0b34a")); p->setBrush(QColor(240, 179, 74, 50)); p->drawRect(r);
  }
  // route
  const RouteView& R = b_->route();
  if (R.valid)
    for (int i = 0; i < R.legs.size(); ++i) {
      const LegView& L = R.legs[i];
      if (L.path.size() < 2) continue;
      QPolygonF poly;
      for (const QPointF& q : L.path) poly << w2s(q.x(), q.y(), v_);
      p->setBrush(Qt::NoBrush);
      p->setPen(QPen(QColor(0, 0, 0, 170), 6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(poly);
      p->setPen(QPen(L.ok ? kLegColors[i % 6] : QColor("#ef5350"), 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(poly);
    }
  QFont f = p->font(); f.setBold(true); f.setPixelSize(12); p->setFont(f);
  const auto& wps = b_->wps();
  for (int i = 0; i < wps.size(); ++i) {
    const QPointF s = w2s(wps[i].x(), wps[i].y(), v_);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(b_->failedLeg() == i ? QColor("#ef5350") : QColor("#ffffff"));
    p->drawEllipse(s, 11, 11);
    p->setPen(QColor("#10151b")); p->drawText(QRectF(s.x() - 11, s.y() - 11, 22, 22), Qt::AlignCenter, QString::number(i + 1));
  }
  if (b_->hasRover()) {
    const QPointF s = w2s(b_->rover().x(), b_->rover().y(), v_);
    QPolygonF tri; tri << QPointF(s.x(), s.y() - 12) << QPointF(s.x() + 10, s.y() + 9) << QPointF(s.x() - 10, s.y() + 9);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(QColor("#46c37b")); p->drawPolygon(tri);
  }
  const int hs = b_->hoverSample();
  if (R.valid && hs >= 0 && hs < R.samples.size()) {
    const QPointF s = w2s(R.samples[hs].x, R.samples[hs].y, v_);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(Qt::white); p->drawEllipse(s, 6, 6);
  }
}

int MapViewItem::hitWaypoint(const QPointF& p) const {
  const auto& w = b_->wps();
  for (int i = w.size() - 1; i >= 0; --i) { const QPointF s = w2s(w[i].x(), w[i].y(), v_); if (std::hypot(s.x() - p.x(), s.y() - p.y()) <= 13) return i; }
  return -1;
}

void MapViewItem::describe(const QPointF& screen) {
  if (!b_) return;
  const QPointF w = s2w(screen);
  if (b_->terrain().contains(w.x(), w.y()))
    emit hoverInfo(QString("x %1  y %2 m    elev %3 m    slope %4 deg").arg(w.x(), 0, 'f', 0).arg(w.y(), 0, 'f', 0)
                       .arg(b_->terrain().elevation(w.x(), w.y()), 0, 'f', 1).arg(b_->terrain().slopeDeg(w.x(), w.y()), 0, 'f', 1));
}

void MapViewItem::mousePressEvent(QMouseEvent* e) {
  if (!b_) return;
  const QPointF p = e->position(), w = s2w(p);
  const int hit = hitWaypoint(p);
  if (e->button() == Qt::RightButton && hit >= 0) { b_->removeWaypoint(hit); return; }
  if (e->button() == Qt::MiddleButton || e->button() == Qt::RightButton || b_->tool() == "pan") {
    drag_ = Drag::Pan; dragStart_ = p; dragView_ = v_; setCursor(Qt::ClosedHandCursor); return;
  }
  if (e->button() != Qt::LeftButton) return;
  if (b_->tool() == "wp") {
    if (hit >= 0) { drag_ = Drag::Waypoint; dragIndex_ = hit; return; }
    b_->addWaypoint(w.x(), w.y());
  } else if (b_->tool() == "rover") {
    b_->setRover(w.x(), w.y());
  } else if (b_->tool() == "keep") {
    drag_ = Drag::Keepout; ko_[0] = ko_[2] = w.x(); ko_[1] = ko_[3] = w.y();
  }
}
void MapViewItem::mouseMoveEvent(QMouseEvent* e) {
  if (!b_) return;
  const QPointF p = e->position(), w = s2w(p);
  describe(p);
  if (drag_ == Drag::Pan) {
    v_.vx = dragView_.vx - (p.x() - dragStart_.x()) / v_.s; v_.vy = dragView_.vy + (p.y() - dragStart_.y()) / v_.s;
    requestRender(); update();
  } else if (drag_ == Drag::Waypoint) b_->moveWaypoint(dragIndex_, w.x(), w.y());
  else if (drag_ == Drag::Keepout) { ko_[2] = w.x(); ko_[3] = w.y(); update(); }
}
void MapViewItem::mouseReleaseEvent(QMouseEvent*) {
  const Drag d = drag_;
  drag_ = Drag::None; unsetCursor();
  if (!b_) return;
  if (d == Drag::Waypoint) b_->commitMove();
  else if (d == Drag::Keepout) {
    if (std::fabs(ko_[2] - ko_[0]) > 1 && std::fabs(ko_[3] - ko_[1]) > 1) b_->addKeepout(ko_[0], ko_[1], ko_[2], ko_[3]); else update();
  }
}
void MapViewItem::hoverMoveEvent(QHoverEvent* e) { describe(e->position()); }
void MapViewItem::wheelEvent(QWheelEvent* e) {
  const QPointF p = e->position(), w = s2w(p);
  const double f = std::exp(e->angleDelta().y() * 0.0015);
  v_.s = std::min(60.0, std::max(1e-3, v_.s * f));
  v_.vx = w.x() - p.x() / v_.s; v_.vy = w.y() - (height() - p.y()) / v_.s;
  requestRender(); update();
}
