"""Real geometry-only consumer smoke test for the four frozen DS-5 asset views.

The worker is executed as an unprivileged UID from a read-only consumer view,
without the repository import path, credentials, evaluator inputs or a solver.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_xyz(path):
    import numpy as np

    if path.suffix == ".npy":
        points = np.load(path, allow_pickle=False)
        require(points.dtype.kind == "f", "NPY must be floating XYZ")
    elif path.suffix == ".pcd":
        # Only the exact binary XYZ PCD schema used by the frozen D07 artifacts
        # is supported; no inferred field offsets or compressed/ASCII fallback.
        with path.open("rb") as stream:
            header = {}
            for _ in range(32):
                line = stream.readline(4096)
                require(line and line.endswith(b"\n"), "unbounded or truncated PCD header")
                if line.startswith(b"#") or not line.strip():
                    continue
                key, *values = line.decode("ascii").split()
                require(key not in header, "duplicate PCD header field")
                header[key] = values
                if key == "DATA":
                    break
            require(header.get("FIELDS") == ["x", "y", "z"] and
                    header.get("SIZE") == ["4", "4", "4"] and
                    header.get("TYPE") == ["F", "F", "F"] and
                    header.get("COUNT") == ["1", "1", "1"] and
                    header.get("DATA") == ["binary"], "unsupported binary XYZ schema")
            n = int(header["POINTS"][0])
            require(n > 0 and n == int(header["WIDTH"][0]) * int(header["HEIGHT"][0]),
                    "PCD declared point count mismatch")
            require(path.stat().st_size - stream.tell() == n * 12,
                    "PCD payload length mismatch")
            points = np.fromfile(stream, dtype="<f4", count=n * 3).reshape(n, 3)
    else:
        raise ValueError("unsupported geometry extension")
    require(points.ndim == 2 and points.shape[1] == 3 and len(points) >= 3,
            "not a nonempty XYZ point cloud")
    require(bool(np.isfinite(points).all()), "nonfinite XYZ")
    axes = int(np.count_nonzero(np.max(points, axis=0) > np.min(points, axis=0)))
    require(axes >= 2, "degenerate geometry")
    return {"points": int(len(points)), "finite_xyz": True, "nonconstant_axes": axes}


def inspect_view(view):
    """Pure consumer-side check. Does not use catalog, evaluator or source ZIP."""
    spec = json.loads((view / "input-manifest.json").read_text())
    require(set(spec) == {"dataset", "query_session", "map_session", "assets",
                          "execution_authorized"} and
            spec["execution_authorized"] is False, "unsafe consumer manifest")
    assets = spec["assets"]
    rows = []
    paths = set()
    for a in assets:
        require(set(a) == {"role", "path", "sha256", "bytes", "access"} and
                a["role"] in {"map", "query"} and a["access"] == "consumer",
                "ineligible role in consumer view")
        rel = Path(a["path"])
        require(not rel.is_absolute() and len(rel.parts) == 2 and
                ".." not in rel.parts and rel.parts[0] == a["role"] and
                rel.as_posix() == a["path"] and a["path"] not in paths,
                "invalid relative geometry path")
        paths.add(a["path"])
        path = view / rel
        require(path.is_file() and not path.is_symlink() and not path.parent.is_symlink()
                and path.resolve().is_relative_to(view.resolve()), "unsafe consumer geometry")
        require(path.stat().st_size == a["bytes"] and digest(path) == a["sha256"],
                "pre-read geometry identity mismatch")
        row = read_xyz(path)
        require(digest(path) == a["sha256"], "post-read geometry identity mismatch")
        rows.append({"role": a["role"], "path": a["path"], **row})
    require(sum(r["role"] == "map" for r in rows) == 1 and
            any(r["role"] == "query" for r in rows), "missing map/query geometry")
    actual = {p.relative_to(view).as_posix() for p in view.rglob("*") if p.is_file()}
    require(actual == paths | {"input-manifest.json"}, "unexpected files in consumer view")
    return {"dataset": spec["dataset"], "query_session": spec["query_session"],
            "map_session": spec["map_session"], "geometry": rows}


def check_counts(mode, cache, spec, doc):
    # Check the decoded GLoc geometry point counts against the original locked
    # geometry-only manifest (NOT the evaluator labels/poses).
    from datasets.asset_handoff import open_locked

    if mode != "d07":
        with open_locked(cache, spec["geometry"]) as archive:
            declared = json.loads(archive.read("manifest.json"))
        expected = {"map/map.npy": declared["map_points"]}
        expected.update({"query/" + q["id"] + ".npy": q["points"] for q in declared["queries"]})
        require({g["path"]: g["points"] for g in doc["geometry"]} == expected,
                "decoded point counts disagree with geometry-only manifest")
    else:
        require(len(doc["geometry"]) == 33, "D07 geometry scope changed")


def qualify(mode, output, offline_cache=None):
    from datasets.asset_handoff import LOCK, build, prove
    from datasets.asset_contract import validate, verify_payload

    require(os.geteuid() == 0, "root controller required")
    spec = json.loads(LOCK.read_text())["assets"][mode]
    with tempfile.TemporaryDirectory(prefix="ds6-assets-") as tmp:
        root = Path(tmp)
        root.chmod(0o711)
        cache = root / "zip"
        cache.mkdir(mode=0o700)
        if offline_cache is not None:
            # Local test only. build() checks all original archive SHAs.
            for role in ("geometry", "reference", "association"):
                if role in spec:
                    name = str(spec[role]["id"]) + ".zip"
                    shutil.copyfile(offline_cache / name, cache / name)
        private, public = root / "private", root / "public"
        manifest, receipt = build(mode, cache, private, public)
        prove(private, public, manifest)
        worker = root / "worker.py"
        shutil.copyfile(Path(__file__), worker)
        worker.chmod(0o444)
        cmd = ["runuser", "-u", "dataset-consumer", "--", "env", "-i",
               "PATH=/usr/bin:/bin", "HOME=/nonexistent", sys.executable, "-I",
               str(worker), "inspect-private-free-view"]
        result = subprocess.run(cmd, cwd=public, check=True, text=True,
                                stdout=subprocess.PIPE)
        doc = json.loads(result.stdout)
        require((doc["dataset"], doc["query_session"], doc["map_session"]) ==
                (spec["dataset"], spec["query_session"], spec["map_session"]),
                "consumer identity mismatch")
        require(sum(r["role"] == "query" for r in doc["geometry"]) == receipt["query_count"],
                "decoded query count mismatch")
        check_counts(mode, cache, spec, doc)
        checked = validate(manifest)
        verify_payload(public, checked["consumer"])
        verify_payload(private, checked["evaluator"])
        prove(private, public, manifest)
        report = {"schema_version": 1, "mode": mode, **doc,
                  "query_count": receipt["query_count"], "scope": receipt["scope"],
                  "source_geometry_artifact_id": spec["geometry"]["id"],
                  "source_geometry_sha256": spec["geometry"]["sha256"],
                  "artifact_hashes_verified": True, "unprivileged_geometry_decode": True,
                  "reference_excluded": True, "read_only_boundary_verified": True,
                  "frame_status": manifest["frame_status"],
                  "independence": manifest["independence"],
                  "registration_ready": False, "algorithm_execution": False,
                  "formal_accuracy": False, "promotion": False}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n")


def main():
    if sys.argv[1:] == ["inspect-private-free-view"]:
        require(os.geteuid() != 0, "worker must be unprivileged")
        require(os.access(Path.cwd(), os.W_OK) is False, "consumer view is writable")
        print(json.dumps(inspect_view(Path.cwd())))
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["d07", "jeplo", "koide-outdoor", "koide-indoor"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--offline-cache", type=Path)
    args = parser.parse_args()
    qualify(args.mode, args.out, args.offline_cache)


if __name__ == "__main__":
    main()
