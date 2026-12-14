// terrain_source.h - big-raster-friendly terrain access for the ground-control map.
//
// The SPGRID01 file is MEMORY-MAPPED, never read whole into RAM, so a multi-GB lunar DEM can be opened. A coarse
// overview pyramid (box-averaged, <= 4096 cells on a side for the finest overview) is built once in the background;
// the map picks the level that matches the zoom, and zoomed-in views read only the visible window of the base file.
// Everything here is read-only after open()/buildOverviews() and safe to use from worker threads.
#pragma once
#include <QFile>
#include <QImage>
#include <QString>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include "sparrow_traverse/height_grid.hpp"

struct MapView {  // map-frame ENU metres; (vx,vy) = world coordinates of the bottom-left pixel
  double s = 1.0;  // pixels per metre
  double vx = 0, vy = 0;
};

class TerrainSource {
 public:
  bool open(const QString& path, QString* err);
  bool isOpen() const { return z_ != nullptr; }
  // Optional co-registered 8-bit shaded-relief image (SPIMG001, same size/cell/origin as the grid), e.g. the NASA
  // hillshade GeoTIFF converted with tools/geotiff_to_spgrid.py --u8. Memory-mapped; used for the "Relief" layer.
  bool openImage(const QString& path, QString* err);
  bool hasImage() const { return g_ != nullptr; }
  // Builds the overview levels. Blocking (run it on a worker thread). Reads the whole base file once, sequentially.
  // progress(0..1) may be called from the calling thread. Returns false if cancelled.
  bool buildOverviews(const std::function<void(double)>& progress = {}, const std::atomic<bool>* cancel = nullptr);
  bool overviewsReady() const { return ready_.load(); }

  int w() const { return w_; }
  int h() const { return h_; }
  double cell() const { return cell_; }
  double originX() const { return ox_; }
  double originY() const { return oy_; }
  double zMin() const { return zmin_; }
  double zMax() const { return zmax_; }
  bool contains(double x, double y) const;
  double elevation(double x, double y) const;   // bilinear on the base grid, metres; NaN over no-data
  bool hasData(double x, double y) const;       // inside the grid AND not a no-data (NaN) cell
  double slopeDeg(double x, double y) const;    // central-difference on the base grid
  double widthM() const { return w_ * cell_; }
  double heightM() const { return h_ * cell_; }
  MapView fit(int pxW, int pxH) const;

  // Hillshade (+ red overlay where terrain is steeper than steepDeg, if > 0) for the view, size pxW x pxH.
  // Transparent outside the grid. Slope shading at coarse levels is approximate (averaged heights).
  QImage render(const MapView& v, int pxW, int pxH, double steepDeg, int style = 0, bool contours = false) const;  // style: 0 shaded relief, 1 elevation colour, 2 slope colour

  // Copy a window [x0,x1)x[y0,y1) of base cells into a planner grid (origin carried over, so map-frame coordinates
  // stay valid). Returns false if the window is empty.
  // If `nodata` is given it receives a mask (1 = unusable) of the no-data cells dilated by 2 cells (the gradient
  // stencil), and no-data heights in `out` are filled with the window's mean valid height so nothing NaN reaches the
  // planner. The caller must treat masked cells as keep-out.
  bool crop(int x0, int y0, int x1, int y1, sparrow::HeightGrid& out, std::vector<std::uint8_t>* nodata = nullptr) const;
  // Same, but block-averaged by `factor` (planner cell = factor * cell). Cell (i,j) covers base cells
  // [x0 + i*factor, x0 + (i+1)*factor); origin is the centre of the first block. A block that is mostly no-data
  // (> 50% NaN) is masked. Used for long routes that would not fit the planner at full resolution.
  bool cropDecimated(int x0, int y0, int x1, int y1, int factor, sparrow::HeightGrid& out, std::vector<std::uint8_t>* nodata = nullptr) const;
  bool hasNoData() const { return hasNoData_; }
  int levelCount() const { return int(levels_.size()); }
  int levelFactor(int i) const { return levels_[std::size_t(i)].f; }

 private:
  struct Level { int f = 1, w = 0, h = 0; std::vector<float> z; std::vector<std::uint8_t> g; };
  struct Ref { const float* z; int w, h, f; };
  Ref ref(int idx) const;  // idx < 0 -> base
  static double bil(const Ref& r, double fx, double fy);

  std::unique_ptr<QFile> file_, imgFile_;
  const std::uint8_t* g_ = nullptr;
  const float* z_ = nullptr;
  int w_ = 0, h_ = 0;
  double cell_ = 1, ox_ = 0, oy_ = 0, zmin_ = 0, zmax_ = 1;
  bool hasNoData_ = false;
  std::vector<Level> levels_;
  std::atomic<bool> ready_{false};
};
