// grid_file.hpp - the preprocessed height-grid file the rover loads (written offline by the Python tool, step 10).
// Format "SPGRID01", little-endian, no compression:
//   char[8] magic | int32 w | int32 h | float64 cell_m | float64 origin_x_m | float64 origin_y_m | float32 z[w*h]
// z is row-major, row 0 = southernmost row (y increases north), column 0 = westernmost (x increases east), metres.
// origin = map-frame ENU metres of the CENTRE of cell (0,0). No GDAL here: this is plain binary I/O.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include "sparrow_traverse/height_grid.hpp"

namespace sparrow {

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "grid_file.hpp assumes a little-endian host (x86-64 and aarch64 Jetson are little-endian)"
#endif

constexpr char kGridMagic[8] = {'S', 'P', 'G', 'R', 'I', 'D', '0', '1'};
constexpr std::int32_t kGridMaxDim = 16384;  // sanity bound, TBD - raise if a bigger grid is ever needed

inline bool writeGridFile(const std::string& path, const HeightGrid& g, std::string* err = nullptr) {
  std::ofstream f(path, std::ios::binary);
  if (!f) { if (err) *err = "cannot open for writing: " + path; return false; }
  const std::int32_t w = g.w, h = g.h;
  f.write(kGridMagic, 8);
  f.write(reinterpret_cast<const char*>(&w), 4);
  f.write(reinterpret_cast<const char*>(&h), 4);
  f.write(reinterpret_cast<const char*>(&g.cell), 8);
  f.write(reinterpret_cast<const char*>(&g.origin_x), 8);
  f.write(reinterpret_cast<const char*>(&g.origin_y), 8);
  f.write(reinterpret_cast<const char*>(g.z.data()), std::streamsize(g.z.size() * 4));
  if (!f) { if (err) *err = "write failed: " + path; return false; }
  return true;
}

inline bool readGridFile(const std::string& path, HeightGrid& out, std::string* err = nullptr) {
  auto fail = [&](const std::string& m) { if (err) *err = m; return false; };
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f) return fail("cannot open: " + path);
  const std::streamsize size = f.tellg();
  f.seekg(0);
  char magic[8];
  std::int32_t w = 0, h = 0;
  double cell = 0, ox = 0, oy = 0;
  if (size < 40) return fail("file too small to be a grid file");
  f.read(magic, 8);
  if (std::memcmp(magic, kGridMagic, 8) != 0) return fail("bad magic (not an SPGRID01 file)");
  f.read(reinterpret_cast<char*>(&w), 4);
  f.read(reinterpret_cast<char*>(&h), 4);
  f.read(reinterpret_cast<char*>(&cell), 8);
  f.read(reinterpret_cast<char*>(&ox), 8);
  f.read(reinterpret_cast<char*>(&oy), 8);
  if (w < 2 || h < 2 || w > kGridMaxDim || h > kGridMaxDim) return fail("grid dimensions out of range");
  if (!(cell > 0.0) || !std::isfinite(cell) || !std::isfinite(ox) || !std::isfinite(oy)) return fail("bad cell size or origin");
  const std::streamsize expected = 40 + std::streamsize(w) * h * 4;
  if (size != expected) return fail("file size does not match header (truncated or trailing data)");
  HeightGrid g(w, h, cell);
  g.origin_x = ox;
  g.origin_y = oy;
  f.read(reinterpret_cast<char*>(g.z.data()), std::streamsize(g.z.size() * 4));
  if (!f) return fail("read failed");
  for (float v : g.z)
    if (!std::isfinite(v)) return fail("grid contains NaN/Inf (fill voids offline before loading)");
  out = std::move(g);
  return true;
}

}  // namespace sparrow
