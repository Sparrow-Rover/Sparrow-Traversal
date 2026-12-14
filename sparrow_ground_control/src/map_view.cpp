#include "map_view.h"
#include <QCursor>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <QtConcurrent>
#include <cmath>

static const QColor kLegColors[] = {QColor("#4c9aff"), QColor("#a78bfa"), QColor("#f472b6"), QColor("#22d3ee"), QColor("#fbbf24"), QColor("#a3e635")};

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
    connect(b_, &Backend::toolChanged, this, [this] { applyToolCursor(); });
    applyToolCursor();
    connect(b_, &Backend::playbackChanged, this, [this] { update(); });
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
  v_.s = std::min(2.5, std::max(1e-3, v_.s * f));  // 12 px per 5 m cell: past that there is no more real detail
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
  const double steep = b_->showSteep() && b_->mapStyle() == 0 ? b_->steepLimitDeg() : 0.0;
  const int style = b_->mapStyle();
  const bool contours = b_->contours();
  renderedView_ = v;
  // Render at the screen's physical resolution (Retina = 2x), otherwise the map is a half-resolution image stretched up
  const double dpr = dpr_();
  MapView pv = v; pv.s *= dpr;
  const int pw = int(std::lround(w * dpr)), ph = int(std::lround(h * dpr));
  renderedDpr_ = dpr;
  watcher_->setFuture(QtConcurrent::run([t, pv, pw, ph, steep, style, contours, dpr] {
    QImage im = t->render(pv, pw, ph, steep, style, contours);
    im.setDevicePixelRatio(dpr);
    return im;
  }));
}

void MapViewItem::paint(QPainter* p) {
  p->fillRect(boundingRect(), QColor("#0b0f14"));
  if (!b_ || !b_->terrain().isOpen()) return;
  p->setRenderHint(QPainter::Antialiasing, true);
  if (!img_.isNull()) {  // draw the last rendered image, transformed to the current view while a new one is made
    const double k = v_.s / imgView_.s;
    const QSizeF logical = img_.deviceIndependentSize();
    const QPointF tl = w2s(imgView_.vx, imgView_.vy + logical.height() / imgView_.s, v_);
    p->setRenderHint(QPainter::SmoothPixmapTransform, true);
    p->drawImage(QRectF(tl.x(), tl.y(), logical.width() * k, logical.height() * k), img_);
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
  drawSearch(p);
  // route
  const RouteView& R = b_->route();
  if (b_->showAlt() && b_->altRoute().valid && b_->activeLeg() < 0 && !b_->playing())  // the as-placed route, dashed grey, under the fastest one
    for (const LegView& L : b_->altRoute().legs) {
      if (L.path.size() < 2 || !L.ok) continue;
      QPolygonF poly;
      for (const QPointF& q : L.path) poly << w2s(q.x(), q.y(), v_);
      p->setBrush(Qt::NoBrush);
      p->setPen(QPen(QColor(0, 0, 0, 120), 5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(poly);
      QPen dash(QColor("#c4ced8"), 2.5, Qt::CustomDashLine, Qt::FlatCap, Qt::RoundJoin); dash.setDashPattern({3.0, 2.5});
      p->setPen(dash); p->drawPolyline(poly);
    }
  if (R.valid)
    for (int i = 0; i < R.legs.size(); ++i) {
      const LegView& L = R.legs[i];
      if (L.path.size() < 2 || !b_->legSearchDone(i)) continue;  // the final path appears once its search has finished
      QPolygonF poly;
      for (const QPointF& q : L.path) poly << w2s(q.x(), q.y(), v_);
      p->setBrush(Qt::NoBrush);
      p->setPen(QPen(QColor(0, 0, 0, 170), 6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(poly);
      p->setPen(QPen(L.ok ? kLegColors[i % 6] : QColor("#e5534b"), 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(poly);
    }
  QFont f = p->font(); f.setBold(true); f.setPixelSize(12); p->setFont(f);
  const auto& wps = b_->wps();
  for (int i = 0; i < wps.size(); ++i) {
    const QPointF s = w2s(wps[i].x(), wps[i].y(), v_);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(b_->waypointFailed(i) ? QColor("#e5534b") : QColor("#ffffff"));
    p->drawEllipse(s, 11, 11);
    p->setPen(QColor("#10151b")); p->drawText(QRectF(s.x() - 11, s.y() - 11, 22, 22), Qt::AlignCenter, QString::number(i + 1));
  }
  if (b_->hasRover()) {
    const QPointF s = w2s(b_->rover().x(), b_->rover().y(), v_);
    QPolygonF tri; tri << QPointF(s.x(), s.y() - 12) << QPointF(s.x() + 10, s.y() + 9) << QPointF(s.x() - 10, s.y() + 9);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(QColor("#46c37b")); p->drawPolygon(tri);
  }
  drawScaleBar(p);
  const int hs = b_->hoverSample();
  if (R.valid && hs >= 0 && hs < R.samples.size()) {
    const QPointF s = w2s(R.samples[hs].x, R.samples[hs].y, v_);
    p->setPen(QPen(QColor("#10151b"), 2)); p->setBrush(Qt::white); p->drawEllipse(s, 6, 6);
  }
}

static const QRgb kRamp[8] = {qRgb(110, 64, 170), qRgb(80, 90, 200), qRgb(50, 130, 215), qRgb(30, 170, 200), qRgb(40, 200, 160), qRgb(120, 220, 110), qRgb(210, 225, 70), qRgb(250, 190, 50)};

void MapViewItem::drawSearch(QPainter* p) {
  const RouteView& R = b_->route();
  if (!R.valid || R.traces.isEmpty() || !b_->searchVisible()) { explSerial_ = -1; return; }
  const int W = int(width()), H = int(height());
  const bool same = explSerial_ == b_->routeSerial() && explImg_.deviceIndependentSize().toSize() == QSize(W, H) && explImg_.devicePixelRatio() == dpr_() && explView_.s == v_.s && explView_.vx == v_.vx && explView_.vy == v_.vy;
  bool full = !same;
  for (int i = 0; i < R.traces.size() && !full; ++i) if (i < explCount_.size() && b_->traceShown(i) < explCount_[i]) full = true;  // scrubbed backwards
  if (full) {
    const double dpr = dpr_();
    explImg_ = QImage(int(std::lround(W * dpr)), int(std::lround(H * dpr)), QImage::Format_ARGB32_Premultiplied);
    explImg_.setDevicePixelRatio(dpr);
    explImg_.fill(Qt::transparent);
    explCount_ = QVector<int>(R.traces.size(), 0);
    explView_ = v_; explSerial_ = b_->routeSerial();
  }
  QPainter ip(&explImg_);
  ip.setPen(Qt::NoPen);
  ip.setRenderHint(QPainter::Antialiasing, true);
  for (int i = 0; i < R.traces.size(); ++i) {
    const TraceLeg& T = R.traces[i];
    const int k = b_->traceShown(i);
    const double sz = std::max(1.6, T.cell * v_.s);
    const int n = std::max(1, int(T.x.size()));
    for (int j = explCount_[i]; j < k; ++j) {
      QColor col(kRamp[std::min(7, j * 8 / n)]);
      col.setAlpha(sz > 3 ? 150 : 120);
      ip.setBrush(col);
      const QPointF s = w2s(T.x[j], T.y[j], v_);
      ip.drawRect(QRectF(s.x() - sz / 2, s.y() - sz / 2, sz, sz));
    }
    explCount_[i] = k;
  }
  ip.end();
  const bool finished = b_->activeLeg() < 0 && !b_->playing();
  p->setOpacity(finished ? 0.5 : 1.0);  // once the replay is done, let the final route stand out
  p->setRenderHint(QPainter::SmoothPixmapTransform, true);
  p->drawImage(0, 0, explImg_);
  p->setOpacity(1.0);
  // the branch the search is probing right now: the parent chain of the newest expansion
  const int a = b_->activeLeg();
  if (a >= 0 && b_->traceShown(a) > 0) {
    const TraceLeg& T = R.traces[a];
    QPolygonF chain;
    int idx = b_->traceShown(a) - 1;
    for (int guard = 0; idx >= 0 && guard < 20000; ++guard, idx = T.parent[idx]) chain << w2s(T.x[idx], T.y[idx], v_);
    p->setBrush(Qt::NoBrush);
    p->setPen(QPen(QColor(255, 255, 255, 230), 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p->drawPolyline(chain);
    if (!chain.isEmpty()) { p->setBrush(QColor("#ffd23f")); p->setPen(QPen(QColor("#10151b"), 1.5)); p->drawEllipse(chain.first(), 5, 5); }
  }
}

void MapViewItem::drawScaleBar(QPainter* p) {
  const double target = 110.0 / v_.s;  // metres spanned by ~110 px
  const double mag = std::pow(10.0, std::floor(std::log10(target)));
  double len = mag;
  for (double m : {1.0, 2.0, 5.0, 10.0}) if (mag * m <= target) len = mag * m;
  const double px = len * v_.s, x = 18, y = height() - 46;
  const QString label = len >= 1000 ? QString::number(len / 1000, 'g', 3) + " km" : QString::number(len, 'g', 3) + " m";
  p->setPen(QPen(QColor(0, 0, 0, 170), 4)); p->drawLine(QPointF(x, y), QPointF(x + px, y));
  p->setPen(QPen(QColor("#e6edf3"), 2)); p->drawLine(QPointF(x, y), QPointF(x + px, y));
  p->drawLine(QPointF(x, y - 4), QPointF(x, y + 4)); p->drawLine(QPointF(x + px, y - 4), QPointF(x + px, y + 4));
  QFont f = p->font(); f.setPixelSize(11); f.setBold(true); p->setFont(f);
  p->setPen(QColor(0, 0, 0, 200)); p->drawText(QPointF(x + 1, y - 7 + 1), label);
  p->setPen(QColor("#e6edf3")); p->drawText(QPointF(x, y - 7), label);
}

int MapViewItem::hitWaypoint(const QPointF& p) const {
  const auto& w = b_->wps();
  for (int i = w.size() - 1; i >= 0; --i) { const QPointF s = w2s(w[i].x(), w[i].y(), v_); if (std::hypot(s.x() - p.x(), s.y() - p.y()) <= 13) return i; }
  return -1;
}

void MapViewItem::describe(const QPointF& screen) {
  if (!b_) return;
  const QPointF w = s2w(screen);
  if (b_->terrain().contains(w.x(), w.y()) && !b_->terrain().hasData(w.x(), w.y()))
    emit hoverInfo(QString("x %1  y %2 m    no data").arg(w.x(), 0, 'f', 0).arg(w.y(), 0, 'f', 0));
  else if (b_->terrain().contains(w.x(), w.y()))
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
  if (b_->tool() == "wp" || b_->tool() == "rover") {
    if (b_->tool() == "wp" && hit >= 0) { drag_ = Drag::Waypoint; dragIndex_ = hit; return; }
    // A press is only a CLICK if it is released without moving; dragging pans the map instead (see mouseMoveEvent).
    drag_ = Drag::Click; dragStart_ = p; dragView_ = v_;
  } else if (b_->tool() == "keep") {
    drag_ = Drag::Keepout; ko_[0] = ko_[2] = w.x(); ko_[1] = ko_[3] = w.y();
  }
}
void MapViewItem::mouseMoveEvent(QMouseEvent* e) {
  if (!b_) return;
  const QPointF p = e->position(), w = s2w(p);
  describe(p);
  if (drag_ == Drag::Click && (p - dragStart_).manhattanLength() > 5) { drag_ = Drag::Pan; setCursor(Qt::ClosedHandCursor); }
  if (drag_ == Drag::Pan) {
    v_.vx = dragView_.vx - (p.x() - dragStart_.x()) / v_.s; v_.vy = dragView_.vy + (p.y() - dragStart_.y()) / v_.s;
    requestRender(); update();
  } else if (drag_ == Drag::Waypoint) b_->moveWaypoint(dragIndex_, w.x(), w.y());
  else if (drag_ == Drag::Keepout) { ko_[2] = w.x(); ko_[3] = w.y(); update(); }
}
void MapViewItem::mouseReleaseEvent(QMouseEvent* e) {
  const Drag d = drag_;
  drag_ = Drag::None; applyToolCursor();
  if (!b_) return;
  if (d == Drag::Click) {  // released without dragging: place the point for the active tool
    const QPointF w = s2w(e->position());
    if (b_->tool() == "wp") b_->addWaypoint(w.x(), w.y()); else if (b_->tool() == "rover") b_->setRover(w.x(), w.y());
    return;
  }
  if (d == Drag::Waypoint) b_->commitMove();
  else if (d == Drag::Keepout) {
    if (std::fabs(ko_[2] - ko_[0]) > 1 && std::fabs(ko_[3] - ko_[1]) > 1) b_->addKeepout(ko_[0], ko_[1], ko_[2], ko_[3]); else update();
  }
}
void MapViewItem::hoverMoveEvent(QHoverEvent* e) { describe(e->position()); }
void MapViewItem::applyToolCursor() {
  if (!b_) return;
  const QString t = b_->tool();
  setCursor(t == "pan" ? Qt::OpenHandCursor : Qt::CrossCursor);
}
void MapViewItem::wheelEvent(QWheelEvent* e) {
  // Trackpad two-finger scroll (pixel deltas, no Ctrl) PANS the map; a mouse wheel, a pinch or Ctrl+scroll ZOOMS.
  if (!e->pixelDelta().isNull() && !(e->modifiers() & Qt::ControlModifier)) {
    v_.vx -= e->pixelDelta().x() / v_.s; v_.vy += e->pixelDelta().y() / v_.s;
    requestRender(); update();
    return;
  }
  const QPointF p = e->position(), w = s2w(p);
  const double f = std::exp(e->angleDelta().y() * 0.0015);
  v_.s = std::min(2.5, std::max(1e-3, v_.s * f));  // 12 px per 5 m cell: past that there is no more real detail
  v_.vx = w.x() - p.x() / v_.s; v_.vy = w.y() - (height() - p.y()) / v_.s;
  requestRender(); update();
}
