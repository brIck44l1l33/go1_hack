import math
from pathlib import Path
import sys
import tempfile
import unittest
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from go1_mapping.scan_math import normalize, StreamGuard
from go1_mapping.map_io import save_grid
from go1_mapping.synthetic_world import ranges_at


class MappingTests(unittest.TestCase):
    def convert(self, ranges, levels=()):
        return normalize(ranges, levels, 0., 359*math.tau/360, math.tau/360, .03, 12.)

    def test_ray_directions_and_endpoint(self):
        source = [1 + i/100. for i in range(360)]
        out, levels, lo, hi, step = self.convert(source, list(range(360)))
        self.assertEqual(len(out), 361)
        self.assertEqual((lo, hi), (-math.pi, math.pi))
        for k, r in enumerate(out):
            original = (k+180) % 360
            theta = original * math.tau/360
            self.assertAlmostEqual(r*math.cos(lo+k*step), source[original]*math.cos(theta))
            self.assertAlmostEqual(r*math.sin(lo+k*step), source[original]*math.sin(theta))
            self.assertEqual(levels[k], original)
        self.assertEqual(out[0], out[-1])
        self.assertEqual(out[180], source[0])  # forward
        self.assertEqual(out[270], source[90])  # left

    def test_invalid_ranges_are_unknown_not_free(self):
        r = [2.] * 360
        r[:5] = [math.nan, math.inf, -math.inf, 0., 13.]
        out, *_ = self.convert(r)
        self.assertTrue(all(math.isinf(v) for v in out[180:185]))
        with self.assertRaises(ValueError):
            self.convert([math.inf]*360)

    def test_reject_geometry(self):
        for n in (89, 359, 2002):
            with self.assertRaises(ValueError):
                self.convert([1.]*n)
        with self.assertRaises(ValueError):
            normalize([1.]*360, [], -math.pi, math.pi, math.tau/360, .03, 12.)
        with self.assertRaises(ValueError):
            self.convert([1.]*360, [1.])

    def test_guard_does_not_resume_after_gap(self):
        g = StreamGuard(1.5)
        self.assertTrue(g.accept(10**9, 0., ('laser', 360)))
        self.assertTrue(g.accept(1100000000, .1, ('laser', 360)))
        self.assertTrue(g.check_timeout(2.))
        self.assertFalse(g.accept(3*10**9, 2., ('laser', 360)))

    def test_guard_time_and_geometry_changes(self):
        for stamp, wall, shape in [(10**9, .1, 360), (9*10**8, .1, 360),
                                   (3*10**9, .1, 360), (1100000000, .1, 720)]:
            g = StreamGuard(1.5)
            self.assertTrue(g.accept(10**9, 0., 360))
            self.assertFalse(g.accept(stamp, wall, shape))
        g = StreamGuard(1.5)
        self.assertEqual(g.check_timeout(1e6), '')  # startup is allowed to wait

    def test_map_export_orientation_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            kwargs = dict(width=3, height=2, resolution=.05, origin=(-1., 2., .2),
                          data=[0, 100, -1, 100, 0, 50], frame='map', stamp={'sec':1})
            out = save_grid(Path(d)/'polygon', **kwargs)
            header, size, maximum, pixels = (out/'map.pgm').read_bytes().split(b'\n', 3)
            self.assertEqual((header, size, maximum), (b'P5', b'3 2', b'255'))
            self.assertEqual(pixels, bytes([0,254,205,254,0,205]))
            config = yaml.safe_load((out/'map.yaml').read_text())
            self.assertEqual(config['origin'], [-1., 2., .2])
            self.assertTrue((out/config['image']).is_file())
            with self.assertRaises(FileExistsError):
                save_grid(out, **kwargs)

    def test_empty_or_corrupt_map_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            for data in ([0]*4, [-1]*4, [0,100,101,-1], [0,100]):
                with self.assertRaises(ValueError):
                    save_grid(Path(d)/'map', width=2, height=2, resolution=.05,
                              origin=(0.,0.,0.), data=data, frame='map', stamp={})
            self.assertFalse((Path(d)/'map').exists())

    def test_synthetic_scan_has_obstacles(self):
        ranges = ranges_at(0., 0., 0.)
        self.assertAlmostEqual(ranges[0], 5.)
        self.assertAlmostEqual(ranges[90], 4.)
        self.assertAlmostEqual(ranges[180], 3.)
        self.assertAlmostEqual(ranges[270], 2.)


if __name__ == '__main__':
    unittest.main()
