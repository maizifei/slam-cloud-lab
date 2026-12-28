"""Immutable map-only qualification; never reads a trajectory or scan."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np

LOCKS = {
    "D03": ("0934237c00731289ec0102b62ebd200fcd6fa18e7d9fd2811f40ddc107751c1d", 336870),
    "D04": ("d80854cdcb6c6cf7bbb57fa69e4ced11770bda6a154253b21781d0e757eace08", 1981707),
}


def sha(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def pcd(p):
    with p.open("rb") as f:
        h = {}
        for _ in range(40):
            line = f.readline().decode("ascii").strip()
            if not line or line.startswith("#"):
                continue
            k, *v = line.split()
            h[k.upper()] = v
            if k.upper() == "DATA":
                break
        if h.get("FIELDS") != ["x", "y", "z"] or h["TYPE"] != ["F"] * 3 or h.get("COUNT", ["1"]*3) != ["1"]*3 or h["DATA"] != ["binary"]:
            raise ValueError(f"not binary XYZ PCD: {h}")
        size = h["SIZE"]
        if size not in (["4"]*3, ["8"]*3):
            raise ValueError(f"unsupported sizes {size}")
        count = int(h["POINTS"][0])
        if count != int(h["WIDTH"][0])*int(h["HEIGHT"][0]):
            raise ValueError("inconsistent point count")
        payload = f.read()
        if len(payload) != count*3*int(size[0]):
            raise ValueError("unexpected PCD payload size")
        a = np.frombuffer(payload, dtype="<f"+size[0]).reshape(-1, 3)
    if not np.isfinite(a).all():
        raise ValueError("nonfinite points")
    return a


def write(path, obj):
    path.write_text(json.dumps(obj, indent=2, sort_keys=True)+"\n")


def locked(ds, path):
    digest, n = LOCKS[ds]
    if sha(path) != digest:
        raise ValueError("source map hash mismatch")
    a = pcd(path)
    if len(a) != n or a.dtype.itemsize != 4:
        raise ValueError("source geometry mismatch")
    return a


def snapshot(path):
    files = [p for p in path.rglob("*") if p.is_file()] if path.is_dir() else [path]
    if not files or any(p.is_symlink() for p in files):
        raise ValueError("empty native map or symlink")
    return {str(p.relative_to(path)) if path.is_dir() else p.name:
            {"sha256": sha(p), "bytes": p.stat().st_size} for p in sorted(files)}


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("prepare")
    p.add_argument("dataset", choices=LOCKS)
    p.add_argument("source", type=Path)
    p.add_argument("isolated", type=Path)
    p.add_argument("receipt", type=Path)
    p.add_argument("--txt", type=Path)
    p = sub.add_parser("snapshot")
    p.add_argument("native", type=Path)
    p.add_argument("receipt", type=Path)
    p = sub.add_parser("verify")
    p.add_argument("dataset", choices=LOCKS)
    p.add_argument("source", type=Path)
    p.add_argument("roundtrip", type=Path)
    p.add_argument("native", type=Path)
    p.add_argument("before", type=Path)
    p.add_argument("receipt", type=Path)
    p.add_argument("--txt", action="store_true")
    args = parser.parse_args()
    if args.cmd == "snapshot":
        write(args.receipt, snapshot(args.native))
        return
    a = locked(args.dataset, args.source)
    if args.cmd == "prepare":
        args.isolated.mkdir(parents=True, exist_ok=False)
        dest = args.isolated/"map.pcd"
        shutil.copyfile(args.source, dest)
        dest.chmod(0o444)
        locked(args.dataset, dest)
        if args.txt:
            np.savetxt(args.txt, a, fmt="%.9g")
        tiles, counts = np.unique(np.floor(a[:, :2].astype(np.float64)/100).astype(np.int64), axis=0, return_counts=True)
        write(args.receipt, {"dataset": args.dataset, "source_map_sha256": LOCKS[args.dataset][0],
                            "points": len(a), "min_xyz": a.min(0).tolist(), "max_xyz": a.max(0).tolist(),
                            "grid100_xy_witness": [{"tile": t.tolist(), "points": int(n)} for t,n in zip(tiles, counts)],
                            "input": "map.pcd only; no scans, poses, labels or GT"})
        return
    if args.txt:
        try:
            b = np.loadtxt(args.roundtrip, comments="#", dtype=np.float64, ndmin=2)
        except ValueError:
            with args.roundtrip.open() as f:
                header = next(line for line in f if line.strip() and not line.startswith("#"))
            if header.lower().strip().replace(",", " ").split() != ["x", "y", "z"]:
                raise
            b = np.loadtxt(args.roundtrip, comments="#", skiprows=1, dtype=np.float64, ndmin=2)
    else:
        b = pcd(args.roundtrip)
    if a.shape != b.shape or not np.isfinite(b).all():
        raise ValueError(f"point count/shape differs {a.shape} vs {b.shape}")
    # Native tiling may reorder: compare the full multiset without alignment.
    # If floating rounding perturbs sort keys, the gate errs on the side of rejection.
    ia = np.lexsort((a[:,2], a[:,1], a[:,0]))
    bf = b.astype(np.float32)
    ib = np.lexsort((bf[:,2], bf[:,1], bf[:,0]))
    err = np.abs(a[ia].astype(np.float64)-b[ib].astype(np.float64))
    maximum = float(err.max())
    comparison = "lexicographic float32 multiset"
    # The text exporter can round coordinates and perturb the lexicographic
    # order. If it preserved original order, directly compare in that order.
    if args.txt:
        direct = float(np.abs(a.astype(np.float64)-b.astype(np.float64)).max())
        if direct < maximum:
            maximum = direct
            comparison = "native original order"
    before = json.loads(args.before.read_text())
    after = snapshot(args.native)
    passed = before == after and maximum <= 1e-4
    write(args.receipt, {"dataset": args.dataset, "points": len(a),
        "source_map_sha256": sha(args.source), "roundtrip_sha256": sha(args.roundtrip),
        "native_immutable_during_reload": before == after, "native_files": after,
        "roundtrip_exact_float32_multiset": bool(np.array_equal(a[ia], bf[ib])),
        "maximum_absolute_component_error_m": maximum, "comparison": comparison, "threshold_m": 1e-4,
        "geometry_pass": passed, "localization_tested": False})
    if not passed:
        raise ValueError("geometry or immutability gate failed")


if __name__ == "__main__":
    main()
