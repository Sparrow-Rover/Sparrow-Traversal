// report_pdf.cpp - a printable A4 report of the plan currently on screen.
//
// Written for a reader who was not at the keyboard (a teammate, the supervisor): it starts with a plain-language verdict,
// then the numbers, what was asked, a map with the route, the leg table, charts, and the caveats. Drawn with QPdfWriter /
// QPainter (Qt Gui only), so it adds no dependency. Light theme: it is meant to be printed or read on paper.
#include "report_pdf.h"
#include <QDateTime>
#include <QFontMetricsF>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
#include <algorithm>
#include <cmath>

namespace {
constexpr double kW = 595, kH = 842, kM = 42;  // A4 in points (resolution 72 dpi), margin
const QColor kInk("#1b2733"), kDim("#5b6b7b"), kFaint("#8a98a6"), kLine("#d5dce3"), kPanel("#f3f6f9"), kAccent("#1f6feb");
const QColor kGood("#1a7f4b"), kGoodBg("#e6f4ec"), kBadC("#b42318"), kBadBg("#fdecea");
const QColor kLeg[] = {QColor("#1f6feb"), QColor("#7c4dff"), QColor("#d6336c"), QColor("#0b9fb8"), QColor("#d98e04"), QColor("#5a9a12")};

struct Doc {
  QPdfWriter& w;
  QPainter& p;
  double y = kM;
  int page = 1;
  void footer() {
    p.setPen(kFaint); QFont f = p.font(); f.setPixelSize(8); f.setBold(false); p.setFont(f);
    p.drawText(QRectF(kM, kH - 30, kW - 2 * kM, 12), Qt::AlignLeft, "Sparrow traverse plan report");
    p.drawText(QRectF(kM, kH - 30, kW - 2 * kM, 12), Qt::AlignRight, QString("Page %1").arg(page));
  }
  void newPage() { footer(); w.newPage(); ++page; y = kM; }
  void ensure(double h) { if (y + h > kH - 48) newPage(); }
  QFont font(int px, bool bold = false) const { QFont f("Helvetica Neue"); f.setPixelSize(px); f.setBold(bold); return f; }
  // wrapped text at the current y; returns its height and advances y
  double text(const QString& s, int px, const QColor& c, bool bold = false, double x = kM, double width = kW - 2 * kM, double gap = 4) {
    p.setFont(font(px, bold)); p.setPen(c);
    const QRectF need = p.boundingRect(QRectF(x, 0, width, 5000), Qt::TextWordWrap, s);
    ensure(need.height() + gap);
    p.drawText(QRectF(x, y, width, need.height() + 2), Qt::TextWordWrap, s);
    y += need.height() + gap;
    return need.height();
  }
  // `follow` = space that must fit below the heading too, so a heading is never left alone at the foot of a page
  void heading(const QString& s, double follow = 40) { ensure(32 + follow); y += 8; text(s, 14, kInk, true, kM, kW - 2 * kM, 2); p.setPen(QPen(kLine, 1)); p.drawLine(QPointF(kM, y), QPointF(kW - kM, y)); y += 8; }
};

QString fmtKv(double v, int d = 1) { return QString::number(v, 'f', d); }

// A small light-theme line chart. x = distance along the route (m). `floorY` < 0 = no floor line.
void drawChart(QPainter& p, const QRectF& r, const QVector<Sample>& S, const QVector<double>& bounds, double (*yOf)(const Sample&), const QString& yUnit,
               const QColor& ink, bool zeroBased, double floorY, double yMaxFixed) {
  p.save();
  p.setPen(QPen(kLine, 1)); p.setBrush(QColor("#ffffff")); p.drawRect(r); p.setBrush(Qt::NoBrush);  // explicit brush: never inherit the previous fill
  if (S.isEmpty()) { p.restore(); return; }
  const QRectF a(r.left() + 44, r.top() + 8, r.width() - 54, r.height() - 28);
  const double xmax = std::max(1.0, S.last().d);
  double lo = 1e300, hi = -1e300;
  for (const Sample& s : S) { lo = std::min(lo, yOf(s)); hi = std::max(hi, yOf(s)); }
  if (zeroBased) lo = 0;
  if (yMaxFixed > 0) hi = yMaxFixed;
  if (hi - lo < 1e-6) hi = lo + 1;
  const double pad = zeroBased ? (hi - lo) * 0.05 : (hi - lo) * 0.1;
  hi += pad; if (!zeroBased) lo -= pad;
  auto X = [&](double d) { return a.left() + d / xmax * a.width(); };
  auto Y = [&](double v) { return a.bottom() - (v - lo) / (hi - lo) * a.height(); };
  QFont f = p.font(); f.setPixelSize(8); p.setFont(f);
  for (int i = 0; i <= 4; ++i) {
    const double v = lo + (hi - lo) * i / 4;
    p.setPen(QPen(QColor("#e8edf2"), 0.7)); p.drawLine(QPointF(a.left(), Y(v)), QPointF(a.right(), Y(v)));
    p.setPen(kDim); p.drawText(QRectF(r.left() + 2, Y(v) - 6, 38, 12), Qt::AlignRight | Qt::AlignVCenter, QString::number(v, 'f', 0));
  }
  for (int i = 0; i <= 4; ++i) {
    const double d = xmax * i / 4;
    p.setPen(kDim);
    p.drawText(QRectF(std::min(X(d) - 30, r.right() - 62), a.bottom() + 3, 60, 12), Qt::AlignHCenter, d >= 1000 ? QString::number(d / 1000, 'f', 2) + " km" : QString::number(d, 'f', 0) + " m");
  }
  p.setPen(QPen(QColor("#b8c2cc"), 0.8, Qt::DashLine));
  for (int i = 0; i + 1 < bounds.size(); ++i) p.drawLine(QPointF(X(bounds[i]), a.top()), QPointF(X(bounds[i]), a.bottom()));
  if (floorY >= 0 && floorY >= lo && floorY <= hi) {
    p.setPen(QPen(kBadC, 1, Qt::DashLine)); p.drawLine(QPointF(a.left(), Y(floorY)), QPointF(a.right(), Y(floorY)));
    p.setPen(kBadC); p.drawText(QPointF(a.left() + 4, Y(floorY) - 3), "battery floor");
  }
  QPolygonF line, area;
  for (const Sample& s : S) line << QPointF(X(s.d), Y(yOf(s)));
  area = line; area << QPointF(X(S.last().d), a.bottom()) << QPointF(X(S.first().d), a.bottom());
  QColor fill = ink; fill.setAlpha(30); p.setPen(Qt::NoPen); p.setBrush(fill); p.drawPolygon(area);
  p.setBrush(Qt::NoBrush); p.setPen(QPen(ink, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p.drawPolyline(line);
  p.setPen(kDim); p.drawText(QRectF(r.left() + 2, r.top() - 1, 60, 10), Qt::AlignLeft, yUnit);
  p.restore();
}

// Map figure: relief + dashed as-placed route + coloured legs + numbered waypoints + rover + scale bar.
QImage mapFigure(const Backend& b, int pxW, int pxH) {
  const RouteView& R = b.route();
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  auto grow = [&](const QPointF& q) { x0 = std::min(x0, q.x()); x1 = std::max(x1, q.x()); y0 = std::min(y0, q.y()); y1 = std::max(y1, q.y()); };
  if (b.hasRover()) grow(b.rover());
  for (const QPointF& q : b.wps()) grow(q);
  for (const LegView& L : R.legs) for (const QPointF& q : L.path) grow(q);
  for (const LegView& L : b.altRoute().legs) for (const QPointF& q : L.path) grow(q);
  if (x0 > x1) { x0 = y0 = 0; x1 = y1 = 100; }
  const double spanX = std::max(60.0, x1 - x0), spanY = std::max(60.0, y1 - y0);
  const double mx = spanX * 0.14, my = spanY * 0.14;
  MapView v;
  v.s = std::min(pxW / (spanX + 2 * mx), pxH / (spanY + 2 * my));
  v.vx = (x0 + x1) / 2 - pxW / v.s / 2; v.vy = (y0 + y1) / 2 - pxH / v.s / 2;
  QImage img = b.terrain().render(v, pxW, pxH, 0.0, 0, false);
  QImage out(pxW, pxH, QImage::Format_ARGB32_Premultiplied);
  out.fill(QColor("#dfe5ea"));
  QPainter p(&out);
  p.setRenderHint(QPainter::Antialiasing, true);
  p.drawImage(0, 0, img);
  auto S = [&](double wx, double wy) { return QPointF((wx - v.vx) * v.s, pxH - (wy - v.vy) * v.s); };
  const double k = pxW / 900.0;  // scale strokes with the image so the figure reads the same at any size
  for (const LegView& L : b.altRoute().legs) {
    if (!L.ok || L.path.size() < 2) continue;
    QPolygonF poly; for (const QPointF& q : L.path) poly << S(q.x(), q.y());
    p.setBrush(Qt::NoBrush); p.setPen(QPen(QColor(0, 0, 0, 110), 5 * k, Qt::SolidLine, Qt::RoundCap)); p.drawPolyline(poly);
    QPen d(QColor("#ffffff"), 2.6 * k, Qt::CustomDashLine, Qt::FlatCap); d.setDashPattern({3.0, 2.5}); p.setPen(d); p.drawPolyline(poly);
  }
  for (int i = 0; i < R.legs.size(); ++i) {
    const LegView& L = R.legs[i];
    if (L.path.size() < 2) continue;
    QPolygonF poly; for (const QPointF& q : L.path) poly << S(q.x(), q.y());
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(255, 255, 255, 230), 7 * k, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p.drawPolyline(poly);
    p.setPen(QPen(L.ok ? kLeg[i % 6] : kBadC, 4 * k, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)); p.drawPolyline(poly);
  }
  QFont f("Helvetica Neue"); f.setBold(true); f.setPixelSize(int(13 * k)); p.setFont(f);
  for (int i = 0; i < b.wps().size(); ++i) {
    const QPointF s = S(b.wps()[i].x(), b.wps()[i].y());
    p.setPen(QPen(QColor("#1b2733"), 2 * k)); p.setBrush(b.waypointFailed(i) ? kBadC : QColor("#ffffff")); p.drawEllipse(s, 12 * k, 12 * k);
    p.setPen(b.waypointFailed(i) ? QColor("#ffffff") : QColor("#1b2733")); p.drawText(QRectF(s.x() - 12 * k, s.y() - 12 * k, 24 * k, 24 * k), Qt::AlignCenter, QString::number(i + 1));
  }
  if (b.hasRover()) {
    const QPointF s = S(b.rover().x(), b.rover().y());
    QPolygonF tri; tri << QPointF(s.x(), s.y() - 14 * k) << QPointF(s.x() + 11 * k, s.y() + 10 * k) << QPointF(s.x() - 11 * k, s.y() + 10 * k);
    p.setPen(QPen(QColor("#1b2733"), 2 * k)); p.setBrush(QColor("#2fbf71")); p.drawPolygon(tri);
  }
  // scale bar: a round length near 1/4 of the width
  const double target = pxW / v.s / 4.0, mag = std::pow(10.0, std::floor(std::log10(target)));
  const double len = (target / mag >= 5 ? 5 : target / mag >= 2 ? 2 : 1) * mag;
  const double bx = 18 * k, by = pxH - 22 * k, bw = len * v.s;
  p.setPen(QPen(QColor(0, 0, 0, 160), 6 * k)); p.drawLine(QPointF(bx, by), QPointF(bx + bw, by));
  p.setPen(QPen(Qt::white, 3 * k)); p.drawLine(QPointF(bx, by), QPointF(bx + bw, by));
  QFont f2("Helvetica Neue"); f2.setBold(true); f2.setPixelSize(int(12 * k)); p.setFont(f2);
  const QString lab = len >= 1000 ? QString::number(len / 1000, 'g', 3) + " km" : QString::number(len, 'g', 3) + " m";
  p.setPen(QColor(0, 0, 0, 200)); p.drawText(QPointF(bx + 1, by - 8 * k + 1), lab); p.setPen(Qt::white); p.drawText(QPointF(bx, by - 8 * k), lab);
  return out;
}
}  // namespace

bool writeReportPdf(const QString& path, const Backend& b, QString* err) {
  auto fail = [&](const QString& m) { if (err) *err = m; return false; };
  const RouteView& R = b.route();
  if (!R.valid || R.legs.isEmpty()) return fail("nothing to export: plan a route first");
  QPdfWriter w(path);
  w.setPageSize(QPageSize(QPageSize::A4));
  w.setPageMargins(QMarginsF(0, 0, 0, 0));
  w.setResolution(72);  // 1 unit = 1 pt, so the layout constants above are points
  w.setTitle("Sparrow traverse plan report");
  w.setCreator("Sparrow ground control");
  QPainter p(&w);
  if (!p.isActive()) return fail("cannot write " + path);
  p.setRenderHint(QPainter::Antialiasing, true);
  p.setRenderHint(QPainter::TextAntialiasing, true);
  Doc d{w, p};

  const bool fastest = R.mode == "fastest";
  QVariantMap oi = b.orderInfo();

  // ---- title -------------------------------------------------------------------------------------------------------------
  d.text("Sparrow traverse plan", 24, kInk, true, kM, kW - 2 * kM, 2);
  d.text("Generated " + QDateTime::currentDateTime().toString("d MMMM yyyy, HH:mm") + "   ·   coordinates are metres in the local map frame (x east, y north)", 9, kDim);
  d.y += 6;

  // ---- verdict ---------------------------------------------------------------------------------------------------------
  QString verdict;
  int okLegs = 0; for (const LegView& L : R.legs) okLegs += L.ok ? 1 : 0;
  if (R.ok) {
    verdict = QString("The planner found a route through all %1 waypoint%2. The rover would drive %3 in about %4 and finish with an estimated %5 Wh of battery%6. "
                      "The hard battery floor the planner never crosses is %7 Wh.")
                  .arg(R.legs.size()).arg(R.legs.size() == 1 ? "" : "s").arg(b.fmtDist(R.dist)).arg(b.fmtTime(R.time)).arg(fmtKv(R.endWh))
                  .arg(R.minWh < R.endWh - 0.5 ? QString(" (the lowest it reaches on the way is %1 Wh)").arg(fmtKv(R.minWh)) : QString()).arg(fmtKv(R.floorWh));
  } else {
    const int fl = R.failedLeg >= 0 ? R.failedLeg : 0;
    verdict = QString("The route could NOT be fully planned. %1 of %2 legs were planned. Leg %3 failed (%4): %5")
                  .arg(okLegs).arg(R.legs.size()).arg(fl + 1).arg(R.legs[fl].reject).arg(R.legs[fl].message);
  }
  {
    d.p.setFont(d.font(11)); const QRectF need = d.p.boundingRect(QRectF(kM + 14, 0, kW - 2 * kM - 28, 5000), Qt::TextWordWrap, verdict);
    const double hh = need.height() + 28;
    d.ensure(hh + 6);
    d.p.setPen(QPen(R.ok ? kGood : kBadC, 1)); d.p.setBrush(R.ok ? kGoodBg : kBadBg); d.p.drawRoundedRect(QRectF(kM, d.y, kW - 2 * kM, hh), 6, 6);
    d.p.setPen(R.ok ? kGood : kBadC); d.p.setFont(d.font(10, true)); d.p.drawText(QPointF(kM + 14, d.y + 17), R.ok ? "RESULT: ROUTE FOUND" : "RESULT: ROUTE NOT FOUND");
    d.p.setPen(kInk); d.p.setFont(d.font(11)); d.p.drawText(QRectF(kM + 14, d.y + 24, kW - 2 * kM - 28, need.height() + 4), Qt::TextWordWrap, verdict);
    d.y += hh + 12;
  }

  // ---- key numbers -----------------------------------------------------------------------------------------------------
  struct Tile { QString k, v; };
  const QVector<Tile> tiles = {{"Distance", R.ok ? b.fmtDist(R.dist) : "-"}, {"Travel time", R.ok ? b.fmtTime(R.time) : "-"},
                               {"Battery at end (estimate)", R.ok ? fmtKv(R.endWh) + " Wh" : "-"}, {"Lowest battery (estimate)", R.ok ? fmtKv(R.minWh) + " Wh" : "-"},
                               {"Planning time", fmtKv(R.planMs, 0) + " ms"}, {"Planning grid", fmtKv(R.planCellM, 0) + " m per cell"}};
  {
    const double tw = (kW - 2 * kM - 16) / 3, th = 46;
    d.ensure(2 * th + 14);
    for (int i = 0; i < tiles.size(); ++i) {
      const QRectF t(kM + (i % 3) * (tw + 8), d.y + (i / 3) * (th + 8), tw, th);
      d.p.setPen(QPen(kLine, 1)); d.p.setBrush(kPanel); d.p.drawRoundedRect(t, 5, 5);
      d.p.setPen(kDim); d.p.setFont(d.font(8)); d.p.drawText(t.adjusted(10, 7, -6, 0), Qt::AlignLeft | Qt::AlignTop, tiles[i].k);
      d.p.setPen(kInk); d.p.setFont(d.font(15, true)); d.p.drawText(t.adjusted(10, 0, -6, -7), Qt::AlignLeft | Qt::AlignBottom, tiles[i].v);
    }
    d.y += 2 * th + 8 + 6;
  }

  // ---- what was asked ----------------------------------------------------------------------------------------------------
  d.heading("What was asked");
  auto row = [&](const QString& k, const QString& v) {
    d.p.setFont(d.font(10)); const QRectF need = d.p.boundingRect(QRectF(kM + 150, 0, kW - 2 * kM - 150, 5000), Qt::TextWordWrap, v);
    d.ensure(need.height() + 5);
    d.p.setPen(kDim); d.p.drawText(QRectF(kM, d.y, 145, need.height() + 2), Qt::AlignLeft | Qt::AlignTop, k);
    d.p.setPen(kInk); d.p.drawText(QRectF(kM + 150, d.y, kW - 2 * kM - 150, need.height() + 2), Qt::TextWordWrap, v);
    d.y += need.height() + 5;
  };
  row("Route type", fastest ? "Fastest: minimise travel time. Slope limits still apply (steep ground is never entered)."
                            : "Safest: trades some speed for gentler slopes and a wider margin from steep ground.");
  row("Slope limit", QString("Climb up to %1 deg along the path (hard limit). The 25 vs 30 deg project requirement is still open, so this is a setting.").arg(fmtKv(b.climbDeg(), 0)));
  row("Sunlight", R.sun ? "Sunlight only: shadowed cells are treated as obstacles at the time the rover would be there." : "Not enforced (shadows ignored).");
  row("Start battery", fmtKv(b.batteryWh(), 0) + " Wh (estimate model, see notes)");
  row("Rover start", b.hasRover() ? QString("x %1 m,  y %2 m").arg(b.rover().x(), 0, 'f', 0).arg(b.rover().y(), 0, 'f', 0) : "not set");
  for (int i = 0; i < b.wps().size(); ++i)
    row(QString("Waypoint %1").arg(i + 1), QString("x %1 m,  y %2 m").arg(b.wps()[i].x(), 0, 'f', 0).arg(b.wps()[i].y(), 0, 'f', 0) +
                                              (b.waypointFailed(i) ? "   (could not be reached)" : ""));
  row("Visiting order", oi.value("visible").toBool() ? "Chosen by the planner for the shortest time (waypoint numbers are as placed)" : "As placed");

  // ---- map ---------------------------------------------------------------------------------------------------------------
  const double figW = kW - 2 * kM, figH = figW * 0.66;
  d.heading("Route on the map", figH + 30);
  {
    const double fw = figW, fh = figH;
    const QImage fig = mapFigure(b, 1500, int(1500 * 0.66));
    d.p.drawImage(QRectF(kM, d.y, fw, fh), fig);
    d.p.setPen(QPen(kLine, 1)); d.p.setBrush(Qt::NoBrush); d.p.drawRect(QRectF(kM, d.y, fw, fh));
    d.y += fh + 6;
    QString cap = "Shaded relief of the lunar south pole (LOLA, 5 m per cell). Coloured lines are the planned legs, in driving order; numbered circles are waypoints "
                  "(numbered as placed); the green triangle is the rover start.";
    if (oi.value("visible").toBool() && oi.value("hasAlt").toBool()) cap += " The dashed white line is the route if the points were visited in the order placed.";
    d.text(cap, 8, kDim);
  }

  // ---- fastest order ---------------------------------------------------------------------------------------------------
  if (oi.value("visible").toBool()) {
    d.heading("Why this visiting order");
    d.text("With 2 or more waypoints the planner can choose the order to visit them. It planned every pair of points and picked the order with the least total driving time.", 10, kInk);
    d.text("Fastest order:  " + oi.value("fastestSeq").toString() + "      " + oi.value("fastest").toString(), 11, kGood, true);
    d.text("As placed:  " + oi.value("placedSeq").toString() + "      " + oi.value("placed").toString(), 11, kDim, true);
    if (!oi.value("saving").toString().isEmpty()) d.text(oi.value("saving").toString(), 10, kInk);
  }

  // ---- legs table ----------------------------------------------------------------------------------------------------------
  d.heading("Leg by leg", 60);
  {
    const double cx[] = {kM, kM + 44, kM + 118, kM + 188, kM + 258, kM + 322, kM + 405};
    d.ensure(26 + 22 * std::min<int>(3, R.legs.size()));
    d.p.setFont(d.font(8, true)); d.p.setPen(kDim);
    const char* heads[] = {"Leg", "Goes to", "Distance", "Time", "Max slope", "Battery (Wh)", "Status"};
    for (int i = 0; i < 7; ++i) d.p.drawText(QPointF(cx[i], d.y + 8), heads[i]);
    d.y += 13; d.p.setPen(QPen(kLine, 1)); d.p.drawLine(QPointF(kM, d.y), QPointF(kW - kM, d.y)); d.y += 4;
    for (int i = 0; i < R.legs.size(); ++i) {
      const LegView& L = R.legs[i];
      d.ensure(22);
      d.p.setBrush(L.ok ? kLeg[i % 6] : kBadC); d.p.setPen(Qt::NoPen); d.p.drawRoundedRect(QRectF(kM, d.y + 3, 4, 12), 2, 2);
      d.p.setFont(d.font(10)); d.p.setPen(kInk);
      d.p.drawText(QPointF(cx[0] + 9, d.y + 13), QString::number(i + 1));
      d.p.drawText(QPointF(cx[1], d.y + 13), "waypoint " + QString::number(b.waypointOfLeg(i) + 1));
      if (L.ok) {
        d.p.drawText(QPointF(cx[2], d.y + 13), b.fmtDist(L.dist)); d.p.drawText(QPointF(cx[3], d.y + 13), b.fmtTime(L.time));
        d.p.drawText(QPointF(cx[4], d.y + 13), fmtKv(L.maxSlope) + " deg");
        d.p.drawText(QPointF(cx[5], d.y + 13), QString("%1 → %2").arg(L.batStart, 0, 'f', 0).arg(L.batEnd, 0, 'f', 0));
        d.p.setPen(kGood); d.p.drawText(QPointF(cx[6], d.y + 13), "planned");
      } else {
        d.p.setPen(kBadC); d.p.drawText(QRectF(cx[2], d.y + 2, kW - kM - cx[2], 16), Qt::AlignLeft | Qt::AlignVCenter, "not planned: " + L.reject);
      }
      d.y += 20;
    }
    d.y += 4;
    d.text("Max slope is the steepest part of that leg along the driving direction. Battery shows the estimated charge at the start and end of the leg.", 8, kDim);
  }

  // ---- charts ----------------------------------------------------------------------------------------------------------------
  if (R.ok && !R.samples.isEmpty()) {
    d.heading("Profiles along the route", 170);
    struct C { QString title, note; double (*f)(const Sample&); QString unit; QColor ink; bool zero; double floorY, ymax; };
    const QVector<C> charts = {
        {"Elevation", "Height of the ground along the path (metres above the lunar datum).", [](const Sample& s) { return s.z; }, "m", QColor("#7c4dff"), false, -1, -1},
        {"Battery remaining", "Estimated charge left. The red line is the hard floor the planner never crosses. Placeholder battery model.", [](const Sample& s) { return s.wh; }, "Wh", QColor("#1f6feb"), true, R.floorWh, R.capWh > 0 ? R.capWh : 330},
        {"Power draw", "Estimated electrical power while driving: it rises on climbs and falls on descents. Placeholder battery model.", [](const Sample& s) { return s.pw; }, "W", QColor("#d98e04"), true, -1, -1}};
    for (const C& c : charts) {
      const double ch = 128;
      d.ensure(ch + 36);
      d.text(c.title, 10, kInk, true, kM, kW - 2 * kM, 1);
      d.text(c.note, 8, kDim, false, kM, kW - 2 * kM, 3);
      drawChart(d.p, QRectF(kM, d.y, kW - 2 * kM, ch), R.samples, R.boundsD, c.f, c.unit, c.ink, c.zero, c.floorY, c.ymax);
      d.y += ch + 12;
    }
    d.text("Vertical dashed lines mark where one leg ends and the next begins.", 8, kDim);
  }

  // ---- notes ---------------------------------------------------------------------------------------------------------------------
  d.heading("How to read this report, and what it does not tell you");
  const QStringList notes = {
      "Battery, power and travel-time figures come from a PLACEHOLDER model, not measurements from the rover. Treat them as relative guidance until the model is calibrated.",
      "Terrain is NASA LOLA elevation data at 5 m per cell. Rocks and features smaller than that are not seen. Long routes are planned on a coarser grid (see 'Planning grid' above), which sees less detail.",
      "Slope limits are hard: a path never enters ground steeper than the limit. The final path is re-checked against the limit after smoothing.",
      "This is a plan, not a command. The app only requests motion. Stopping and safing are handled on the rover itself (onboard watchdogs and the hardware E-stop); the app's STOP button is a request and never replaces them.",
      QString("Planning window: %1 m per cell; planned in %2 ms.").arg(fmtKv(R.planCellM, 0)).arg(fmtKv(R.planMs, 0))};
  for (const QString& n : notes) d.text("•  " + n, 9, kInk, false, kM + 4, kW - 2 * kM - 8, 5);

  d.footer();
  p.end();
  return true;
}
