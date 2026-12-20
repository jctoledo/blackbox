import importlib.util
import io
import math
from pathlib import Path
import unittest

path = Path(__file__).resolve().parents[1] / 'tools/python/calibration_replay.py'
spec = importlib.util.spec_from_file_location('calibration_replay', path)
cr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cr)


class CalibrationReplay(unittest.TestCase):
    def test_gaps_and_invalid_files(self):
        metadata = b'{"version":1,"boot_id":23}'
        head = cr.HEADER.pack(b'BBC1', 0, 0, len(metadata), 1, 0) + metadata
        report = {}
        self.assertEqual(list(cr.frames(io.BytesIO(head), report)), [])
        self.assertFalse(report['complete'])
        for tail in (b'X', cr.HEADER.pack(b'BBC1', 2, 0, 0, 2, 0),
                     cr.HEADER.pack(b'BBC1', 1, 0, 1, 2, 0) + b'\x02'):
            with self.assertRaises(ValueError):
                list(cr.frames(io.BytesIO(head + tail), {}))

    def test_bias_covariance_and_heading_wrap(self):
        m = cr.MotionEKF(12., math.pi-.01)
        for _ in range(500):
            m.predict(.04, .2, .1)
            m.correct(12., -math.pi+.01)
        self.assertLess(abs(m.x[2]-.2), .05)
        self.assertLess(abs(m.x[3]-.1), .05)
        for i in range(4):
            self.assertGreater(m.p[i][i], 0)
            for j in range(4):
                self.assertAlmostEqual(m.p[i][j], m.p[j][i])

    def test_open_forecasts_ignore_intermediate_gps(self):
        class Sink(list):
            writerow = list.append
        out = Sink()
        runner = cr.Replay(out)
        for i in range(7):
            t = i*40000
            runner.accept('gps', t, dict(seq=i, speed_mps=10 if i == 0 else 20,
                                         course_rad=0., date_ddmmyy=201226, utc_us=t, validity=3))
            runner.accept('prediction', t, dict(mode=1, dt_s=.04, forward_mps2=1., heading_rad_s=0.))
            runner.accept('ekf', t, dict(seq=i, coasts=0, pre_e=0., pre_n=10., gain_e=.7))
        self.assertAlmostEqual(next(row[5] for row in out if row[2] == 200), 10.2)
        runner.accept('loss', 300000, dict(lost=4))
        self.assertFalse(runner.probes)
        self.assertEqual(runner.lost, 4)
