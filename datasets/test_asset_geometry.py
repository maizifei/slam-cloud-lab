"""Geometry adapter tests; no network or reference artifacts required."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from datasets.asset_geometry import digest, inspect_view, read_xyz


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.xyz = np.array([[0, 1, 0], [1, 0, 1], [2, 2, 3]], dtype="<f4")

    def pcd(self, path):
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(
            b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
            b"TYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\n"
            b"DATA binary\n" + self.xyz.tobytes())

    def view(self):
        paths = [self.root / "map/map.pcd", self.root / "query/q.npy"]
        self.pcd(paths[0])
        paths[1].parent.mkdir()
        np.save(paths[1], self.xyz)
        rows = [{"path": p.relative_to(self.root).as_posix(), "role": p.parent.name,
                 "sha256": digest(p), "bytes": p.stat().st_size,
                 "access": "consumer"} for p in paths]
        doc = {"dataset": "test", "map_session": "m", "query_session": "q",
               "assets": rows, "execution_authorized": False}
        manifest = self.root / "input-manifest.json"
        manifest.write_text(json.dumps(doc))
        return paths, manifest, doc

    def test_both_formats(self):
        self.view()
        doc = inspect_view(self.root)
        self.assertEqual([r["points"] for r in doc["geometry"]], [3, 3])
        self.assertTrue(all(r["finite_xyz"] for r in doc["geometry"]))

    def test_pcd_short_payload(self):
        p = self.root / "a.pcd"
        self.pcd(p)
        p.write_bytes(p.read_bytes()[:-1])
        with self.assertRaisesRegex(ValueError, "length mismatch"):
            read_xyz(p)

    def test_nonfinite_npy(self):
        p = self.root / "a.npy"
        self.xyz[0, 0] = np.nan
        np.save(p, self.xyz)
        with self.assertRaisesRegex(ValueError, "nonfinite"):
            read_xyz(p)

    def test_evaluator_role_refused(self):
        _, manifest, doc = self.view()
        doc["assets"][1]["access"] = "evaluator"
        manifest.write_text(json.dumps(doc))
        with self.assertRaisesRegex(ValueError, "ineligible role"):
            inspect_view(self.root)

    def test_payload_mismatch(self):
        paths, _, _ = self.view()
        paths[0].write_bytes(paths[0].read_bytes() + b"x")
        with self.assertRaisesRegex(ValueError, "identity mismatch"):
            inspect_view(self.root)

    def test_unlisted_file_refused(self):
        self.view()
        (self.root / "unlisted").touch()
        with self.assertRaisesRegex(ValueError, "unexpected files"):
            inspect_view(self.root)


if __name__ == "__main__":
    unittest.main()
