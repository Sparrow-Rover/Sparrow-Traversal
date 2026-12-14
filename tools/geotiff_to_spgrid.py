#!/usr/bin/env python3
"""Offline GeoTIFF -> SPGRID01 converter (streams tile rows; never holds the whole raster in RAM).

OFFLINE TOOL, not part of any rover package. Needs `numpy` and `tifffile` (tifffile is only used to read the TIFF
tags and tile offsets). It decodes DEFLATE + floating-point-predictor tiles itself with zlib, so `imagecodecs` is NOT
needed. Handles tiled, little-endian, single-band float32 GeoTIFF / BigTIFF with DEFLATE (+ predictor 1 or 3).

Frame: the output grid is a LOCAL map frame, x = east, y = north, cell (0,0) = south-west pixel centre at (0, 0) m,
row 0 = south (the TIFF's row 0 is north, so rows are flipped). A sidecar <out>.json records how to get back to the
source projection (polar stereographic metres). Over a window of a few km the local frame is a good approximation of
ENU; it is NOT a geodetically exact ENU at large distances.

  geotiff_to_spgrid.py in.tif out.spgrid [--scale 1000] [--level N] [--crop x0 y0 x1 y1] [--nan-fill VALUE]
    --scale   multiply values (LOLA LDEM is in km -> 1000 gives metres)
    --level   read overview page N (N=0 full resolution; each level halves the resolution, cell size doubles)
    --crop    pixel window in the chosen level, x0 y0 x1 y1 (x1/y1 exclusive), TIFF row order (y0 = northmost row)
"""
import argparse
import json
import multiprocessing as mp
import os
import struct
import sys
import time
import zlib

import numpy as np
import tifffile

_STATE = {}


def decode_tile_u8(raw, tw, th, predictor, compression):
    if compression in (8, 32946):
        raw = zlib.decompress(raw)
    a = np.frombuffer(raw, np.uint8).reshape(th, tw)
    if predictor in (2, 3):  # horizontal differencing (the float predictor degenerates to this for 1-byte samples)
        a = np.cumsum(a, axis=1, dtype=np.uint8)
    elif predictor != 1:
        raise ValueError(f"unsupported predictor {predictor}")
    return a


def decode_tile(raw, tw, th, predictor, compression):
    if compression in (8, 32946):
        raw = zlib.decompress(raw)
    elif compression != 1:
        raise ValueError(f"unsupported TIFF compression {compression}")
    if predictor == 3:  # floating-point predictor (TIFF Technical Note 3)
        a = np.frombuffer(raw, np.uint8).reshape(th, tw * 4)
        a = np.cumsum(a, axis=1, dtype=np.uint8)       # undo byte-wise horizontal differencing
        a = a.reshape(th, 4, tw).transpose(0, 2, 1)    # byte planes (MSB first) -> per-sample bytes
        return np.ascontiguousarray(a).view(">f4").reshape(th, tw).astype("<f4")
    if predictor == 1:
        return np.frombuffer(raw, "<f4").reshape(th, tw)
    raise ValueError(f"unsupported predictor {predictor}")


def _init(path, level, u8=False):
    with tifffile.TiffFile(path) as t:
        p = t.pages[level]
        _STATE.update(path=path, tw=p.tilewidth, th=p.tilelength, w=p.imagewidth, h=p.imagelength,
                      offs=list(p.dataoffsets), cnts=list(p.databytecounts),
                      pred=int(p.predictor), comp=int(p.compression), u8=u8)
    _STATE["f"] = open(path, "rb")


def _band(args):
    """Decode tile row `ty`, return (ty, array of shape (th, w))."""
    ty, = args
    s = _STATE
    tw, th, w = s["tw"], s["th"], s["w"]
    ntx = (w + tw - 1) // tw
    out = np.empty((th, ntx * tw), "u1" if s["u8"] else "<f4")
    dec = decode_tile_u8 if s["u8"] else decode_tile
    for tx in range(ntx):
        i = ty * ntx + tx
        s["f"].seek(s["offs"][i])
        out[:, tx * tw:(tx + 1) * tw] = dec(s["f"].read(s["cnts"][i]), tw, th, s["pred"], s["comp"])
    return ty, out[:, :w]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src"); ap.add_argument("dst")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--level", type=int, default=0)
    ap.add_argument("--crop", type=int, nargs=4, metavar=("X0", "Y0", "X1", "Y1"))
    ap.add_argument("--nan-fill", type=float, default=None, help="replace NaN with this value (after scaling)")
    ap.add_argument("--u8", action="store_true", help="8-bit image raster (e.g. a hillshade) -> SPIMG01; 0 = no data")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()

    with tifffile.TiffFile(a.src) as t:
        if a.level >= len(t.pages):
            sys.exit(f"level {a.level} out of range (file has {len(t.pages)} pages)")
        p = t.pages[a.level]
        if p.dtype != (np.uint8 if a.u8 else np.float32) or p.samplesperpixel != 1 or not p.is_tiled:
            sys.exit("only tiled single-band float32 (or, with --u8, uint8) TIFFs are supported")
        W, H, tw, th = p.imagewidth, p.imagelength, p.tilewidth, p.tilelength
        p0 = t.pages[0]
        pxs = p0.tags["ModelPixelScaleTag"].value[0]
        tie = p0.tags["ModelTiepointTag"].value
        nodata = p0.tags["GDAL_NODATA"].value if "GDAL_NODATA" in p0.tags else None
        scale_ratio = p0.imagewidth / W
        cell = pxs * scale_ratio
    x0, y0, x1, y1 = a.crop if a.crop else (0, 0, W, H)
    if not (0 <= x0 < x1 <= W and 0 <= y0 < y1 <= H):
        sys.exit(f"crop outside the {W}x{H} raster")
    ow, oh = x1 - x0, y1 - y0
    bpp = 1 if a.u8 else 4
    print(f"{a.src} level {a.level}: {W}x{H} px, {cell:g} m/px; writing {ow}x{oh} = {ow*oh*bpp/1e9:.2f} GB", flush=True)

    ty0, ty1 = y0 // th, (y1 - 1) // th
    nan_count, zmin, zmax = 0, np.inf, -np.inf
    t0 = time.time()
    with open(a.dst, "wb") as out:
        out.write((b"SPIMG001" if a.u8 else b"SPGRID01") + struct.pack("<iiddd", ow, oh, cell, 0.0, 0.0))
        out.truncate(40 + ow * oh * bpp)
        with mp.Pool(a.workers, initializer=_init, initargs=(a.src, a.level, a.u8)) as pool:
            for k, (ty, band) in enumerate(pool.imap(_band, [(t_,) for t_ in range(ty0, ty1 + 1)])):
                r0 = max(y0, ty * th); r1 = min(y1, ty * th + band.shape[0])
                if a.u8:
                    blk = band[r0 - ty * th:r1 - ty * th, x0:x1]
                    out.seek(40 + (y1 - r1) * ow)
                    out.write(np.ascontiguousarray(blk[::-1]).tobytes())
                    if k % 10 == 0:
                        print(f"  tile row {k+1}/{ty1-ty0+1}  {time.time()-t0:.0f}s", flush=True)
                    continue
                blk = band[r0 - ty * th:r1 - ty * th, x0:x1].astype("<f4", copy=True)
                if a.scale != 1.0:
                    blk *= np.float32(a.scale)
                nans = np.isnan(blk)
                if nans.any():
                    nan_count += int(nans.sum())
                    if a.nan_fill is not None:
                        blk[nans] = np.float32(a.nan_fill)
                good = blk[~nans] if nans.any() else blk
                if good.size:
                    zmin = min(zmin, float(good.min())); zmax = max(zmax, float(good.max()))
                # TIFF row r (0 = north) -> output row (y1-1-r) so output row 0 is the southernmost row
                out.seek(40 + (y1 - r1) * ow * 4)
                out.write(np.ascontiguousarray(blk[::-1]).tobytes())
                if k % 10 == 0:
                    print(f"  tile row {k+1}/{ty1-ty0+1}  {time.time()-t0:.0f}s", flush=True)
    meta = {
        "source": os.path.basename(a.src), "format": "SPIMG001" if a.u8 else "SPGRID01", "level": a.level, "cell_m": cell,
        "width": ow, "height": oh, "value_scale": a.scale,
        "frame": "local map frame: x east, y north, cell(0,0) = south-west pixel centre at (0,0) m",
        "source_crs": "Moon 2000 south polar stereographic (see GeoTIFF GeoKeys); source metres",
        "source_x_of_local_x0_m": tie[3] + (x0 + 0.5) * cell,
        "source_y_of_local_y0_m": tie[4] - (y1 - 1 + 0.5) * cell,
        "source_nodata": nodata, "nan_cells": nan_count, "nan_filled_with": a.nan_fill,
        "z_min": zmin if np.isfinite(zmin) else None, "z_max": zmax if np.isfinite(zmax) else None,
    }
    with open(a.dst + ".json", "w") as f:
        json.dump(meta, f, indent=2)
    if a.u8:
        print(f"done in {time.time()-t0:.0f}s")
    else:
        print(f"done in {time.time()-t0:.0f}s: z range {zmin:.3f}..{zmax:.3f}, NaN cells {nan_count}")


if __name__ == "__main__":
    main()
