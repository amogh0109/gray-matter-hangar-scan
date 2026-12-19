"""Synthetic tests. No simulator files or aircraft geometry required."""

import io
import json
import math
import struct
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np

import evaluate


class TestEvaluation(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=evaluate.HERE)
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        self.cloud = folder / "scan.ply"
        self.mesh = folder / "test.stl"
        self.metadata = folder / "scan.json"
        self.output = folder / "report.json"
        self.write_mesh([(0, 0, 0, 1, 0, 0, 0, 1, 0)])

    def write_mesh(self, faces):
        with self.mesh.open("wb") as out:
            out.write(struct.pack("<80sI", b"test", len(faces)))
            for face in faces:
                out.write(struct.pack("<12fH", 0, 0, 1, *face, 0))

    def write_cloud(self, points, binary=False):
        fmt = "binary_little_endian" if binary else "ascii"
        with self.cloud.open("wb") as out:
            out.write((f"ply\nformat {fmt} 1.0\nelement vertex {len(points)}\n"
                       "property double x\nproperty double y\nproperty double z\n"
                       "property uchar red\nend_header\n").encode())
            for x, y, z in points:
                if binary:
                    out.write(struct.pack("<3dB", x, y, z, 255))
                else:
                    out.write(f"{x} {y} {z} 255\n".encode())

    def measure(self, samples=1000):
        return evaluate.evaluate(self.cloud, self.mesh, None, samples, 42)

    def test_face_edge_vertex_and_cutoff(self):
        self.write_cloud([(0.2, 0.3, 0.002), (0.2, 0.3, 0.002),
                          (0.5, -0.004, 0.003), (-0.006, -0.008, 0),
                          (0.3, 0.3, -0.1), (0.3, 0.3, 0.100001)])
        stats = self.measure()["points"]
        self.assertEqual((stats["total"], stats["accepted"], stats["dropped"]), (6, 5, 1))
        self.assertAlmostEqual(stats["rms_point_to_mesh_mm"],
                               math.sqrt((2**2 + 2**2 + 5**2 + 10**2 + 100**2) / 5))

    def test_area_weighting_and_separate_radii(self):
        # Tiny separated faces with area ratio 1:4. Only the smaller one is
        # covered at 3 mm. The second observation is 50 mm above its face.
        self.write_mesh([(0, 0, 0, .001, 0, 0, 0, .001, 0),
                         (1, 0, 0, 1, .002, 0, 1, 0, .002)])
        self.write_cloud([(0, 0, 0), (1.05, 0, 0)])
        first = self.measure(100_000)
        self.assertEqual(first, self.measure(100_000))
        self.assertAlmostEqual(first["mesh_area_m2"], 2.5e-6, delta=1e-12)
        self.assertAlmostEqual(first["coverage"]["3mm"]["percent"], 20, delta=.6)
        self.assertEqual(first["coverage"]["100mm"]["percent"], 100)
        self.assertAlmostEqual(first["points"]["rms_point_to_mesh_mm"], 50 / math.sqrt(2))

    def test_uniform_surface_disk_and_duplicate_invariance(self):
        # A 3 mm disk fits entirely in a right triangle with 20 mm legs.
        self.write_mesh([(0, 0, 0, .02, 0, 0, 0, .02, 0)])
        self.write_cloud([(.005, .005, 0)])
        result = self.measure(210_000)["coverage"]
        self.assertAlmostEqual(result["3mm"]["percent"], 100 * math.pi * 9 / 200, delta=.4)
        self.write_cloud([(.005, .005, 0)] * 3)
        self.assertEqual(result, self.measure(210_000)["coverage"])

    def test_empty_and_all_dropped(self):
        for points in ([], [(0.2, 0.2, 0.101)]):
            self.write_cloud(points)
            result = self.measure()
            self.assertEqual(result["points"]["dropped"], len(points))
            self.assertIsNone(result["points"]["rms_point_to_mesh_mm"])
            for stats in result["coverage"].values():
                self.assertEqual(stats["percent"], 0)
                self.assertEqual(stats["wilson_95_percent"][0], 0)
                self.assertGreater(stats["wilson_95_percent"][1], 0)

    def test_binary_cli_scale_then_translate(self):
        self.write_cloud([(11.5, 2.1, 3.001)], binary=True)
        self.metadata.write_text('{"aircraftScale":2,"aircraftOffset":[10,2,3]}')
        args = ["--cloud", str(self.cloud), "--mesh", str(self.mesh),
                "--output", str(self.output), "--samples", "1000"]
        with redirect_stdout(io.StringIO()) as console:
            evaluate.main(args)
        result = json.loads(self.output.read_text())
        self.assertEqual(result, json.loads(console.getvalue()))
        self.assertEqual(result["mesh_area_m2"], 2)
        self.assertAlmostEqual(result["points"]["rms_point_to_mesh_mm"], 1)
        with redirect_stdout(io.StringIO()):
            evaluate.main(args + ["--identity"])
        self.assertEqual(json.loads(self.output.read_text())["points"]["dropped"], 1)

    def test_invalid_inputs(self):
        self.write_cloud([(np.nan, 0, 0)])
        with self.assertRaises(ValueError):
            self.measure()
        self.metadata.write_text('{"aircraftOffset":[1,2]}')
        with self.assertRaises(ValueError):
            evaluate.read_transform(self.metadata)


if __name__ == "__main__":
    unittest.main()
