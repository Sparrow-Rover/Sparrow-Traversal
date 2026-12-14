#include "terrain_source.h"
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

static_assert(Q_BYTE_ORDER == Q_LITTLE_ENDIAN, "SPGRID01 is little-endian; this build assumes a little-endian host");

namespace {
constexpr qint64 kHeader = 40;
constexpr int kMaxOverviewDim = 5000;  // finest overview <= 5000 x 5000 floats (100 MB)
}  // namespace

bool TerrainSource::open(const QString& path, QString* err) {
  auto fail = [&](const QString& m) { if (err) *err = m; return false; };
  auto f = std::make_unique<QFile>(path);
  if (!f->open(QIODevice::ReadOnly)) return fail("cannot open " + path + ": " + f->errorString());
  char hdr[kHeader];
  if (f->read(hdr, kHeader) != kHeader) return fail("file too short for an SPGRID01 header");
  if (std::memcmp(hdr, "SPGRID01", 8) != 0) return fail("not an SPGRID01 file (bad magic)");
  qint32 w, h;
  double cell, ox, oy;
  std::memcpy(&w, hdr + 8, 4); std::memcpy(&h, hdr + 12, 4);
  std::memcpy(&cell, hdr + 16, 8); std::memcpy(&ox, hdr + 24, 8); std::memcpy(&oy, hdr + 32, 8);
  if (w < 2 || h < 2 || !(cell > 0) || !std::isfinite(cell) || !std::isfinite(ox) || !std::isfinite(oy))
    return fail("implausible grid header");
  const qint64 bytes = qint64(w) * qint64(h) * 4;
  if (f->size() != kHeader + bytes) return fail("file size does not match its header");
  uchar* m = f->map(kHeader, bytes);
  if (!m) return fail("could not memory-map the file: " + f->errorString());
  file_ = std::move(f);
  z_ = reinterpret_cast<const float*>(m);
  w_ = w; h_ = h; cell_ = cell; ox_ = ox; oy_ = oy;
  levels_.clear();
  ready_ = false;
  return true;
}

bool TerrainSource::openImage(const QString& path, QString* err) {
  auto fail = [&](const QString& m) { if (err) *err = m; return false; };
  if (!z_) return fail("open the elevation grid first");
  auto f = std::make_unique<QFile>(path);
  if (!f->open(QIODevice::ReadOnly)) return fail("cannot open " + path + ": " + f->errorString());
  char hdr[kHeader];
  if (f->read(hdr, kHeader) != kHeader || std::memcmp(hdr, "SPIMG001", 8) != 0) return fail("not an SPIMG001 image file");
  qint32 w, h; double cell, ox, oy;
  std::memcpy(&w, hdr + 8, 4); std::memcpy(&h, hdr + 12, 4);
  std::memcpy(&cell, hdr + 16, 8); std::memcpy(&ox, hdr + 24, 8); std::memcpy(&oy, hdr + 32, 8);
  if (w != w_ || h != h_ || std::fabs(cell - cell_) > 1e-9 || std::fabs(ox - ox_) > 1e-6 || std::fabs(oy - oy_) > 1e-6)
    return fail("image does not match the elevation grid (size, cell or origin differ)");
  if (f->size() != kHeader + qint64(w) * h) return fail("image file size does not match its header");
  uchar* m = f->map(kHeader, qint64(w) * h);
  if (!m) return fail("could not memory-map the image: " + f->errorString());
  imgFile_ = std::move(f);
  g_ = m;
  return true;
}

bool TerrainSource::buildOverviews(const std::function<void(double)>& progress, const std::atomic<bool>* cancel) {
  if (!z_) return false;
  levels_.clear();
  int f0 = 1;
  while ((std::max(w_, h_) + f0 - 1) / f0 > kMaxOverviewDim) f0 *= 2;
  double lo = 1e300, hi = -1e300;
  bool nanSeen = false;
  auto boxLevel = [&](const float* src, int sw, int sh, int sf, int tf, Level& L, bool trackRange) {
    // average tf x tf blocks of src (itself a level with factor sf); output factor sf*tf
    L.f = sf * tf; L.w = (sw + tf - 1) / tf; L.h = (sh + tf - 1) / tf;
    L.z.assign(std::size_t(L.w) * std::size_t(L.h), 0.f);
    for (int y = 0; y < L.h; ++y) {
      if (cancel && cancel->load()) return false;
      for (int x = 0; x < L.w; ++x) {
        double sum = 0; int n = 0;
        for (int dy = 0; dy < tf; ++dy) {
          const int yy = y * tf + dy; if (yy >= sh) break;
          for (int dx = 0; dx < tf; ++dx) {
            const int xx = x * tf + dx; if (xx >= sw) break;
            const float v = src[std::size_t(yy) * std::size_t(sw) + std::size_t(xx)];
            if (std::isnan(v)) { if (trackRange) nanSeen = true; continue; }  // no-data: ignore in the average
            sum += v; ++n;
            if (trackRange) { lo = std::min<double>(lo, v); hi = std::max<double>(hi, v); }
          }
        }
        L.z[std::size_t(y) * std::size_t(L.w) + std::size_t(x)] = n ? float(sum / n) : std::numeric_limits<float>::quiet_NaN();
      }
      if (progress && trackRange && (y & 63) == 0) progress(0.9 * double(y) / L.h);
    }
    return true;
  };
  Level first;
  if (!boxLevel(z_, w_, h_, 1, std::max(2, f0), first, true)) return false;  // f0==1 still builds the factor-2 level
  zmin_ = lo; zmax_ = hi;
  hasNoData_ = nanSeen;
  levels_.push_back(std::move(first));
  while (std::max(levels_.back().w, levels_.back().h) > 16) {
    Level next;
    const Level& p = levels_.back();
    if (!boxLevel(p.z.data(), p.w, p.h, p.f, 2, next, false)) return false;
    levels_.push_back(std::move(next));
  }
  if (g_) {  // image pyramid, same level sizes as the elevation pyramid; 0 = no data and is left out of the mean
    for (std::size_t li = 0; li < levels_.size(); ++li) {
      Level& L = levels_[li];
      const std::uint8_t* src = li == 0 ? g_ : levels_[li - 1].g.data();
      const int sw = li == 0 ? w_ : levels_[li - 1].w, sh = li == 0 ? h_ : levels_[li - 1].h;
      const int tf = li == 0 ? L.f : 2;
      L.g.assign(std::size_t(L.w) * std::size_t(L.h), 0);
      for (int y = 0; y < L.h; ++y) {
        if (cancel && cancel->load()) return false;
        for (int x = 0; x < L.w; ++x) {
          unsigned sum = 0, n = 0;
          for (int dy = 0; dy < tf && y * tf + dy < sh; ++dy)
            for (int dx = 0; dx < tf && x * tf + dx < sw; ++dx) {
              const unsigned v = src[std::size_t(y * tf + dy) * std::size_t(sw) + std::size_t(x * tf + dx)];
              if (v) { sum += v; ++n; }
            }
          L.g[std::size_t(y) * std::size_t(L.w) + std::size_t(x)] = n ? std::uint8_t((sum + n / 2) / n) : 0;
        }
      }
    }
  }
  if (progress) progress(1.0);
  ready_ = true;
  return true;
}

TerrainSource::Ref TerrainSource::ref(int idx) const {
  if (idx < 0) return {z_, w_, h_, 1};
  const Level& L = levels_[std::size_t(idx)];
  return {L.z.data(), L.w, L.h, L.f};
}

double TerrainSource::bil(const Ref& r, double fx, double fy) {
  if (!std::isfinite(fx) || !std::isfinite(fy)) return 0.0;  // int(NaN) is UB; a bad view must not read out of bounds
  fx = std::min(std::max(fx, 0.0), double(r.w - 1));
  fy = std::min(std::max(fy, 0.0), double(r.h - 1));
  const int x0 = int(fx), y0 = int(fy), x1 = std::min(x0 + 1, r.w - 1), y1 = std::min(y0 + 1, r.h - 1);
  const double ax = fx - x0, ay = fy - y0;
  auto at = [&](int x, int y) { return double(r.z[std::size_t(y) * std::size_t(r.w) + std::size_t(x)]); };
  return (at(x0, y0) * (1 - ax) + at(x1, y0) * ax) * (1 - ay) + (at(x0, y1) * (1 - ax) + at(x1, y1) * ax) * ay;
}

bool TerrainSource::contains(double x, double y) const {
  return z_ && x >= ox_ - cell_ / 2 && x <= ox_ + (w_ - 0.5) * cell_ && y >= oy_ - cell_ / 2 && y <= oy_ + (h_ - 0.5) * cell_;
}
double TerrainSource::elevation(double x, double y) const {
  if (!contains(x, y)) return std::numeric_limits<double>::quiet_NaN();
  return bil(ref(-1), (x - ox_) / cell_, (y - oy_) / cell_);
}
bool TerrainSource::hasData(double x, double y) const { return contains(x, y) && std::isfinite(elevation(x, y)); }
double TerrainSource::slopeDeg(double x, double y) const {
  const Ref r = ref(-1);
  const double fx = (x - ox_) / cell_, fy = (y - oy_) / cell_;
  const double gx = (bil(r, fx + 1, fy) - bil(r, fx - 1, fy)) / (2 * cell_), gy = (bil(r, fx, fy + 1) - bil(r, fx, fy - 1)) / (2 * cell_);
  return std::atan(std::hypot(gx, gy)) * 180.0 / M_PI;
}

MapView TerrainSource::fit(int pxW, int pxH) const {
  MapView v;
  if (!z_ || pxW <= 0 || pxH <= 0) return v;
  v.s = std::min(pxW / widthM(), pxH / heightM()) * 0.96;
  v.vx = ox_ - cell_ / 2 - (pxW / v.s - widthM()) / 2;
  v.vy = oy_ - cell_ / 2 - (pxH / v.s - heightM()) / 2;
  return v;
}

namespace {
struct Stop { double t; int r, g, b; };
// Perceptually ordered dark-blue -> cyan -> green -> yellow ramp (viridis-like), the usual look of LOLA colour maps.
QRgb ramp(double t) {
  static const Stop S[] = {{0.00, 68, 1, 84}, {0.25, 59, 82, 139}, {0.50, 33, 144, 140}, {0.75, 93, 201, 99}, {1.00, 253, 231, 37}};
  t = std::min(1.0, std::max(0.0, t));
  for (int i = 0; i < 4; ++i)
    if (t <= S[i + 1].t) {
      const double f = (t - S[i].t) / (S[i + 1].t - S[i].t);
      return qRgb(int(S[i].r + f * (S[i + 1].r - S[i].r)), int(S[i].g + f * (S[i + 1].g - S[i].g)), int(S[i].b + f * (S[i + 1].b - S[i].b)));
    }
  return qRgb(253, 231, 37);
}
}  // namespace

QImage TerrainSource::render(const MapView& v, int pxW, int pxH, double steepDeg, int style, bool contours) const {
  QImage img(pxW, pxH, QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::transparent);
  if (!z_ || pxW <= 0 || pxH <= 0) return img;
  if (!(v.s > 0) || !std::isfinite(v.s) || !std::isfinite(v.vx) || !std::isfinite(v.vy)) return img;
  const double mpp = 1.0 / v.s;
  int best = -1;  // base
  if (ready_.load())
    for (int i = 0; i < int(levels_.size()); ++i)
      if (levels_[std::size_t(i)].f * cell_ <= mpp) best = i;
  const Ref r = ref(best);
  const double lc = cell_ * r.f;  // metres per cell at this level
  // Two lights: a low key sun (raking light shows craters and ridges) and a weak fill from the opposite side, plus a
  // curvature-based ambient-occlusion term, so relief reads like a photograph of regolith rather than a flat plot.
  auto lightVec = [](double azDeg, double elDeg, double& lx, double& ly, double& lz) {
    const double a = azDeg * M_PI / 180.0, e = elDeg * M_PI / 180.0;
    lx = std::sin(a) * std::cos(e); ly = std::cos(a) * std::cos(e); lz = std::sin(e);
  };
  double Lx, Ly, Lz, Fx, Fy, Fz;
  lightVec(315.0, 24.0, Lx, Ly, Lz);
  lightVec(120.0, 55.0, Fx, Fy, Fz);
  // Co-registered shaded-relief image at the same pyramid level, if one was opened and its pyramid is built.
  const std::uint8_t* gp = nullptr;
  if (g_) gp = best < 0 ? g_ : (levels_[std::size_t(best)].g.empty() ? nullptr : levels_[std::size_t(best)].g.data());
  auto gbil = [&](double fx, double fy) {  // bilinear 0..255; 0 = no image data here
    fx = std::min(std::max(fx, 0.0), double(r.w - 1)); fy = std::min(std::max(fy, 0.0), double(r.h - 1));
    const int ix = int(fx), iy = int(fy), jx = std::min(ix + 1, r.w - 1), jy = std::min(iy + 1, r.h - 1);
    const double ax = fx - ix, ay = fy - iy;
    auto at = [&](int x, int y) { return double(gp[std::size_t(y) * std::size_t(r.w) + std::size_t(x)]); };
    const double v00 = at(ix, iy), v10 = at(jx, iy), v01 = at(ix, jy), v11 = at(jx, jy);
    if (v00 == 0 || v10 == 0 || v01 == 0 || v11 == 0) return 0.0;
    return (v00 * (1 - ax) + v10 * ax) * (1 - ay) + (v01 * (1 - ax) + v11 * ax) * ay;
  };
  // Elevation colours/contours stretch over the 2nd-98th percentile of what is on screen (auto-contrast), so local
  // relief shows instead of saturating against the 7 km range of the whole map.
  double cLo = zmin_, cHi = zmax_;
  {
    std::vector<double> sm;
    for (int iy = 0; iy < 40; ++iy)
      for (int ix = 0; ix < 40; ++ix) {
        const double wx = v.vx + (ix + 0.5) / 40.0 * pxW / v.s, wy = v.vy + (iy + 0.5) / 40.0 * pxH / v.s;
        if (wx < ox_ || wx > ox_ + (w_ - 1) * cell_ || wy < oy_ || wy > oy_ + (h_ - 1) * cell_) continue;
        const double z = bil(r, ((wx - ox_) / cell_ - (r.f - 1) * 0.5) / r.f, ((wy - oy_) / cell_ - (r.f - 1) * 0.5) / r.f);
        if (std::isfinite(z)) sm.push_back(z);
      }
    if (sm.size() > 20) {
      std::sort(sm.begin(), sm.end());
      cLo = sm[sm.size() * 2 / 100]; cHi = sm[sm.size() * 98 / 100];
      if (cHi - cLo < 5.0) cHi = cLo + 5.0;
    }
  }
  // contour interval: a "nice" step giving roughly 8 lines across the visible elevation range; every 5th is an index line
  double cInt = 0;
  if (contours) {
    const double raw = (cHi - cLo) / 8.0;
    const double mag = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-3))));
    const double m = raw / mag;
    cInt = (m < 1.5 ? 1.0 : m < 3.5 ? 2.0 : m < 7.5 ? 5.0 : 10.0) * mag;
  }
  const double pxStep = 1.0 / v.s / cell_ / r.f;  // one screen pixel, in cells of this level
  const double steepTan = steepDeg > 0 ? std::tan(steepDeg * M_PI / 180.0) : 1e300;
  const double x0 = ox_ - cell_ / 2, x1 = ox_ + (w_ - 0.5) * cell_, y0 = oy_ - cell_ / 2, y1 = oy_ + (h_ - 0.5) * cell_;
  for (int py = 0; py < pxH; ++py) {
    QRgb* line = reinterpret_cast<QRgb*>(img.scanLine(py));
    const double wy = v.vy + (pxH - py - 0.5) / v.s;
    if (wy < y0 || wy > y1) continue;
    for (int px = 0; px < pxW; ++px) {
      const double wx = v.vx + (px + 0.5) / v.s;
      if (wx < x0 || wx > x1) continue;
      const double fx = ((wx - ox_) / cell_ - (r.f - 1) * 0.5) / r.f, fy = ((wy - oy_) / cell_ - (r.f - 1) * 0.5) / r.f;
      const double z = bil(r, fx, fy);
      if (!std::isfinite(z)) { line[px] = qRgba(14, 17, 22, 255); continue; }  // no-data: near-black
      double gx = (bil(r, fx + 0.5, fy) - bil(r, fx - 0.5, fy)) / lc, gy = (bil(r, fx, fy + 0.5) - bil(r, fx, fy - 0.5)) / lc;
      if (!std::isfinite(gx) || !std::isfinite(gy)) gx = gy = 0.0;  // edge of the data: flat shading
      const double nl = std::sqrt(gx * gx + gy * gy + 1.0);
      double lum;
      const double gv = (gp && style == 0) ? gbil(fx, fy) : 0.0;
      if (gv > 0) {  // NASA shaded relief: stretch 90..240 to 0.08..1 for a crisper, brighter image
        lum = std::min(1.0, std::max(0.0, (gv - 90.0) / 150.0)) * 0.92 + 0.08;
      } else {
        const double key = std::max(0.0, (-gx * Lx - gy * Ly + Lz) / nl);
        const double fill = std::max(0.0, (-gx * Fx - gy * Fy + Fz) / nl);
        const double lap = (bil(r, fx + 1, fy) + bil(r, fx - 1, fy) + bil(r, fx, fy + 1) + bil(r, fx, fy - 1) - 4.0 * z) / lc;
        const double ao = std::isfinite(lap) ? 1.0 - std::min(0.35, std::max(-0.15, 3.0 * lap)) : 1.0;  // concave = darker
        lum = std::pow(std::min(1.0, std::max(0.0, (0.10 + 0.78 * key + 0.16 * fill) * ao)), 0.85);
      }
      double rr, gg, bb;
      if (style == 1 || style == 2) {  // colour map modulated by the relief shading so craters stay readable
        const double u = style == 1 ? (z - cLo) / (cHi - cLo) : std::atan(std::hypot(gx, gy)) * 180.0 / M_PI / 30.0;
        const QRgb c = ramp(u);
        const double m = 0.45 + 0.85 * lum;
        rr = qRed(c) * m; gg = qGreen(c) * m; bb = qBlue(c) * m;
      } else {
        // clean light relief: cool grey-white, with a soft elevation tint (blue-grey low -> sand high) so a hill and a
        // hollow read differently even where the shading is ambiguous
        const double u = std::min(1.0, std::max(0.0, (z - cLo) / (cHi - cLo)));
        const double tr = 96 + 130 * u, tg = 124 + 82 * u, tb = 162 + 8 * u;
        const double k = 0.30;
        rr = (236 * (1 - k) + tr * k) * lum; gg = (237 * (1 - k) + tg * k) * lum; bb = (240 * (1 - k) + tb * k) * lum;
        if (steepTan < 1e200) {  // soft-edged tint, not a hard per-cell threshold (that read as pixelated blotches)
          const double sl = std::hypot(gx, gy), t0 = steepTan * 0.90, t1 = steepTan * 1.10;
          double a = std::min(1.0, std::max(0.0, (sl - t0) / (t1 - t0)));
          a = a * a * (3 - 2 * a) * 0.22;
          rr = rr * (1 - a) + 229 * a; gg = gg * (1 - a) + 72 * a; bb = bb * (1 - a) + 77 * a;
        }
      }
      if (cInt > 0) {
        const double zr = bil(r, fx + pxStep, fy), zu = bil(r, fx, fy + pxStep);
        const double k0 = std::floor(z / cInt), k1 = std::floor(zr / cInt), k2 = std::floor(zu / cInt);
        if (std::isfinite(zr) && std::isfinite(zu) && (k0 != k1 || k0 != k2)) {
          const double kk = std::max(k0, std::max(k1, k2));
          const bool index = std::fmod(std::fabs(kk), 5.0) == 0.0;
          const double a = index ? 0.60 : 0.30;
          rr = rr * (1 - a) + 24 * a; gg = gg * (1 - a) + 34 * a; bb = bb * (1 - a) + 52 * a;
        }
      }
      line[px] = qRgb(int(std::min(255.0, std::max(0.0, rr))), int(std::min(255.0, std::max(0.0, gg))), int(std::min(255.0, std::max(0.0, bb))));
    }
  }
  return img;
}

bool TerrainSource::crop(int x0, int y0, int x1, int y1, sparrow::HeightGrid& out, std::vector<std::uint8_t>* nodata) const {
  x0 = std::max(0, x0); y0 = std::max(0, y0); x1 = std::min(w_, x1); y1 = std::min(h_, y1);
  if (!z_ || x1 - x0 < 2 || y1 - y0 < 2) return false;
  out = sparrow::HeightGrid(x1 - x0, y1 - y0, cell_);
  out.origin_x = ox_ + x0 * cell_;
  out.origin_y = oy_ + y0 * cell_;
  for (int y = y0; y < y1; ++y)
    std::memcpy(&out.z[std::size_t(y - y0) * std::size_t(out.w)], z_ + std::size_t(y) * std::size_t(w_) + std::size_t(x0), std::size_t(out.w) * 4);
  double sum = 0; std::size_t n = 0;
  for (float v : out.z) if (std::isfinite(v)) { sum += v; ++n; }
  const bool anyNaN = n != out.z.size();
  if (nodata) nodata->assign(out.z.size(), 0);
  if (anyNaN) {
    const float fill = n ? float(sum / double(n)) : 0.f;
    if (nodata) {
      for (int y = 0; y < out.h; ++y)
        for (int x = 0; x < out.w; ++x)
          if (!std::isfinite(out.z[out.idx(x, y)]))
            for (int dy = -2; dy <= 2; ++dy)
              for (int dx = -2; dx <= 2; ++dx)
                if (out.in(x + dx, y + dy)) (*nodata)[out.idx(x + dx, y + dy)] = 1;
    }
    for (float& v : out.z) if (!std::isfinite(v)) v = fill;
  }
  return true;
}

bool TerrainSource::cropDecimated(int x0, int y0, int x1, int y1, int f, sparrow::HeightGrid& out, std::vector<std::uint8_t>* nodata) const {
  if (f <= 1) return crop(x0, y0, x1, y1, out, nodata);
  x0 = std::max(0, x0); y0 = std::max(0, y0); x1 = std::min(w_, x1); y1 = std::min(h_, y1);
  const int ow = (x1 - x0) / f, oh = (y1 - y0) / f;  // whole blocks only
  if (!z_ || ow < 2 || oh < 2) return false;
  out = sparrow::HeightGrid(ow, oh, cell_ * f);
  out.origin_x = ox_ + (x0 + (f - 1) * 0.5) * cell_;
  out.origin_y = oy_ + (y0 + (f - 1) * 0.5) * cell_;
  std::vector<std::uint8_t> bad(out.z.size(), 0);
  double sum = 0; std::size_t n = 0;
  for (int j = 0; j < oh; ++j)
    for (int i = 0; i < ow; ++i) {
      double s = 0; int c = 0;
      for (int dy = 0; dy < f; ++dy) {
        const float* row = z_ + std::size_t(y0 + j * f + dy) * std::size_t(w_) + std::size_t(x0 + i * f);
        for (int dx = 0; dx < f; ++dx) if (std::isfinite(row[dx])) { s += row[dx]; ++c; }
      }
      const std::size_t k = out.idx(i, j);
      if (c * 2 > f * f) { out.z[k] = float(s / c); sum += out.z[k]; ++n; } else { out.z[k] = 0.f; bad[k] = 1; }
    }
  if (nodata) nodata->assign(out.z.size(), 0);
  const float fill = n ? float(sum / double(n)) : 0.f;
  for (int j = 0; j < oh; ++j)
    for (int i = 0; i < ow; ++i)
      if (bad[out.idx(i, j)]) {
        out.z[out.idx(i, j)] = fill;
        if (nodata)
          for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
              if (out.in(i + dx, j + dy)) (*nodata)[out.idx(i + dx, j + dy)] = 1;
      }
  return true;
}
