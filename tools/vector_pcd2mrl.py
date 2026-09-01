#!/usr/bin/env python3
"""Convert VECtor-style Ouster .pcd sweeps into the okvis2-x `lidar0/data.csv` format.

The VECtor `*.synced.lidar` folders hold one binary PCD per sweep, organised as an
Ouster range image (HEIGHT=128 rings x WIDTH=2048 columns) with a per-point `t`
field giving the nanosecond offset from the start of the sweep. The points are
raw sensor-frame measurements (not de-skewed), which is exactly what okvis2-x
wants: it interpolates a pose per point timestamp itself.

okvis2-x reads `<dataset>/lidar0/data.csv` as one point per row:

    timestamp [ns], x, y, z, intensity

Timestamps must be absolute nanoseconds and ascending; xyz are metres in the
LiDAR frame {L}. See XDatasetReader::readNextLidarData().

Usage:
    python3 vector_pcd2mrl.py <pcd_dir> [-o <dataset_root>] [--ring-stride N] [--col-stride N]

    # VECtor corridors_dolly1, full resolution
    python3 vector_pcd2mrl.py /path/corridors-dolly/corridors_dolly1.synced.lidar \
        -o /path/corridors-dolly

    # quarter density (halve rings and columns), ~4x smaller and faster
    python3 vector_pcd2mrl.py ... --ring-stride 2 --col-stride 2
"""

import argparse
import sys
from pathlib import Path

import numpy as np

# PCD `TYPE` letter -> numpy kind
_KIND = {"F": "f", "U": "u", "I": "i"}

_ROW_DTYPE = np.dtype([("t", "i8"), ("x", "f8"), ("y", "f8"), ("z", "f8"), ("i", "i4")])


def parse_pcd_header(raw):
    """Return (dtype, width, height, npoints, data_offset) for a binary PCD blob."""
    end = raw.find(b"DATA ")
    if end < 0:
        raise ValueError("no DATA line in PCD header")
    eol = raw.index(b"\n", end)
    header = raw[:eol].decode("ascii", "replace")
    data_offset = eol + 1

    fields = {}
    for line in header.splitlines():
        if not line or line.startswith("#"):
            continue
        key, _, rest = line.partition(" ")
        fields[key.upper()] = rest.strip()

    if fields.get("DATA") != "binary":
        raise ValueError("only DATA binary is supported, got %r" % fields.get("DATA"))

    names = fields["FIELDS"].split()
    sizes = [int(v) for v in fields["SIZE"].split()]
    types = fields["TYPE"].split()
    counts = [int(v) for v in fields["COUNT"].split()]

    # Build a numpy dtype mirroring the on-disk layout. PCL writes padding as
    # `_` fields, which may repeat, so give each a unique name.
    spec = []
    for i, (name, size, typ, count) in enumerate(zip(names, sizes, types, counts)):
        fmt = "<%s%d" % (_KIND[typ], size)
        if name == "_":
            nbytes = size * count
            spec.append(("_pad%d" % i, "u1") if nbytes == 1 else ("_pad%d" % i, "u1", nbytes))
        elif count == 1:
            spec.append((name, fmt))
        else:
            spec.append((name, fmt, count))
    dtype = np.dtype(spec)

    width, height = int(fields["WIDTH"]), int(fields["HEIGHT"])
    npoints = int(fields["POINTS"])
    if dtype.itemsize != sum(s * c for s, c in zip(sizes, counts)):
        raise ValueError("dtype size %d disagrees with header" % dtype.itemsize)
    return dtype, width, height, npoints, data_offset


def frame_start_ns(stem):
    """`1643091436.096091` -> 1643091436096091000, without float rounding."""
    sec, _, frac = stem.partition(".")
    return int(sec) * 1_000_000_000 + int(frac.ljust(9, "0")[:9])


def load_sweep(path, ring_stride, col_stride):
    """Return (ts_ns, xyz, intensity) for one sweep, ordered by ascending time."""
    raw = path.read_bytes()
    dtype, width, height, npoints, off = parse_pcd_header(raw)
    if width * height != npoints:
        raise ValueError("%s: WIDTH*HEIGHT != POINTS" % path.name)
    # PCL pads the file tail to a page boundary, so slice exactly POINTS records
    # instead of trusting the file length.
    need = npoints * dtype.itemsize
    if len(raw) - off < need:
        raise ValueError("%s: truncated (%d < %d bytes)" % (path.name, len(raw) - off, need))
    a = np.frombuffer(raw, dtype=dtype, count=npoints, offset=off)

    # Reshape to the range image (rings x columns) and transpose: all rings of a
    # column share one `t`, so column-major order is already time-sorted.
    def img(name):
        return a[name].reshape(height, width)[::ring_stride, ::col_stride].T.reshape(-1)

    rng = img("range")
    t = img("t").astype(np.int64)
    xyz = np.stack([img("x"), img("y"), img("z")], axis=1).astype(np.float64)
    intensity = img("intensity")

    # range == 0 marks a non-return; okvis2-x rejects non-finite rays anyway.
    keep = (rng > 0) & np.isfinite(xyz).all(axis=1)
    return (frame_start_ns(path.stem) + t[keep], xyz[keep], intensity[keep])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pcd_dir", type=Path, help="folder of *.pcd sweeps")
    ap.add_argument("-o", "--out-root", type=Path, default=None,
                    help="dataset root; lidar0/data.csv is written under it (default: parent of pcd_dir)")
    ap.add_argument("--ring-stride", type=int, default=1, help="keep every Nth ring (default 1)")
    ap.add_argument("--col-stride", type=int, default=1, help="keep every Nth azimuth column (default 1)")
    ap.add_argument("--precision", type=int, default=4, help="decimals for x/y/z in metres (default 4 = 0.1 mm)")
    ap.add_argument("--limit", type=int, default=0, help="only convert the first N sweeps (0 = all)")
    ap.add_argument("--skip-seconds", type=float, default=0.0,
                    help="drop points in the first N seconds of the recording. okvis2-x's synchronous app "
                         "pushes LiDAR into a 500k-point BLOCKING queue (ThreadedSlam::addLidarMeasurement), "
                         "which the mapper only drains once the estimator has states. At full OS0-128 density "
                         "500k points is ~2 sweeps (~0.2 s), so if the visual-inertial front-end needs longer "
                         "than that to initialise, the reader thread blocks, events stop flowing and the run "
                         "deadlocks. Skipping past initialisation avoids it (5.0 works for VECtor corridors, "
                         "where the front-end needs ~3.5 s and the okvis2 trajectory only starts at 3.0 s).")
    args = ap.parse_args()

    pcds = sorted(args.pcd_dir.glob("*.pcd"), key=lambda p: frame_start_ns(p.stem))
    if not pcds:
        sys.exit("no .pcd files in %s" % args.pcd_dir)
    if args.limit:
        pcds = pcds[: args.limit]

    out_root = args.out_root or args.pcd_dir.parent
    out_dir = out_root / "lidar0"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "data.csv"

    fmt = "%%d,%%.%df,%%.%df,%%.%df,%%d" % ((args.precision,) * 3)
    total, last_ts, n_backwards, first_ts = 0, -1, 0, None
    start_ns = frame_start_ns(pcds[0].stem) + int(args.skip_seconds * 1e9)

    with open(out_path, "w", buffering=1 << 22) as f:
        f.write("#timestamp [ns],x,y,z,intensity\n")
        for i, p in enumerate(pcds):
            ts, xyz, intensity = load_sweep(p, args.ring_stride, args.col_stride)
            if start_ns > 0:
                keep = ts >= start_ns
                ts, xyz, intensity = ts[keep], xyz[keep], intensity[keep]
            if ts.size == 0:
                continue
            if first_ts is None:
                first_ts = int(ts[0])
            if ts[0] <= last_ts:
                # okvis2-x merges streams by comparing one pending row per
                # stream, so a non-monotonic file silently mis-orders the fusion.
                n_backwards += 1
            last_ts = ts[-1]

            # Keep the timestamp an int64 column: a nanosecond epoch needs 19
            # significant digits and would lose ~100 ns through a float64 buffer.
            block = np.empty(ts.size, dtype=_ROW_DTYPE)
            block["t"] = ts
            block["x"], block["y"], block["z"] = xyz.T
            block["i"] = intensity
            np.savetxt(f, block, fmt=fmt)
            total += ts.size

            if (i + 1) % 25 == 0 or i + 1 == len(pcds):
                print("  %4d/%d sweeps, %d points, %.2f GiB"
                      % (i + 1, len(pcds), total, out_path.stat().st_size / 2**30), flush=True)

    print("wrote %s" % out_path)
    print("  sweeps:      %d" % len(pcds))
    print("  points:      %d  (%.0f pts/sweep)" % (total, total / max(len(pcds), 1)))
    print("  size:        %.2f GiB" % (out_path.stat().st_size / 2**30))
    print("  time span:   %d .. %d ns" % (first_ts if first_ts is not None else 0, last_ts))
    if n_backwards:
        print("  WARNING: %d sweeps started at or before the previous sweep's last point;"
              " timestamps are not strictly ascending." % n_backwards)


if __name__ == "__main__":
    main()
