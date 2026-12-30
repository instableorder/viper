#!/usr/bin/env python3
"""Tests for viper_log.py. Run: python3 -I tools/bench/test_viper_log.py"""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import viper_log as vl  # noqa: E402

SNAPSHOT = ("[   16.210] [t=      5776] INFO  render   gpu 5.88 ms: display (mfd_l) 0.035 shadow cull 0 0.048 "
            "shadow draw 0 0.010 scene 2.170 clouds far keep 0.276 tonemap 0.070 hud 0.007 tonemap 0.070 hud 0.007; "
            "terrain 542 drawn, 1032 resident, 0 pending, level 18, load 4.5 ms, 0 shadow updates (1032 since start), "
            "nodes per grid 16: 127 32: 124, 2899 k tris; memory 3607 MB used, 26157 MB left; settings: render scale "
            "1.00, headset sharp to 0.70, msaa 4, terrain 4.0 px, houses from 0.5 px, clouds target at 0.82, close 0.50, far 320 steps; peak "
            "since last line: scene 2.898 shadow cull 0 0.052 tonemap 0.727")
WINDOW = ("[    7.395] [t=      2274] INFO  perf     454.5 ticks/s, tick mean 0.008 ms p99 0.018 max 0.102 | "
          "41.0 fps, frame mean 27.74 ms p99 341.62 max 681.70 | dropped ticks 0")


def frame_line(index, span, **passes):
    listed = ",".join('{"name":"%s","ms":%.4f}' % (n.replace("_", " "), ms) for n, ms in passes.items())
    return ('[    1.863] [t=       146] WARN  render   spike: {"frame":%d,"span_ms":%.4f,"passes":[%s],'
            '"uploaded_this_frame":0,"shadow_updates":0}' % (index, span, listed))


class ViperLog(unittest.TestCase):
    def test_percentile_is_one_of_the_samples_as_in_the_bench(self):
        values = [float(v) for v in range(1, 101)]
        self.assertEqual(vl.percentile(values, 99.0), 99.0)
        self.assertEqual(vl.percentile([3.0, 1.0, 2.0], 99.0), 3.0)
        self.assertEqual(vl.percentile([], 99.0), 0.0)
        self.assertEqual(vl.median([1.0, 2.0, 3.0, 10.0]), 2.5)

    def test_a_pass_name_may_end_in_a_number_and_come_twice(self):
        passes = vl.passes_of("shadow cull 0 0.048 shadow draw 0 0.010 tonemap 0.070 hud 0.007 tonemap 0.070")
        self.assertEqual(passes["shadow cull 0"], 0.048)
        self.assertEqual(passes["shadow draw 0"], 0.010)
        self.assertAlmostEqual(passes["tonemap"], 0.140)
        self.assertNotIn("shadow cull", passes)

    def test_snapshot_has_passes_settings_and_peaks(self):
        (shot,) = vl.read_snapshots([SNAPSHOT, "[    1.000] [t= 1] INFO  render   renderer ready"])
        self.assertEqual((shot.at_s, shot.total_ms), (16.21, 5.88))
        self.assertEqual(shot.passes["display (mfd_l)"], 0.035)
        self.assertEqual(shot.passes["clouds far keep"], 0.276)
        self.assertNotIn("terrain", shot.passes)
        self.assertTrue(shot.settings.startswith("render scale 1.00, headset sharp to 0.70"))
        self.assertTrue(shot.settings.endswith("clouds target at 0.82, close 0.50, far 320 steps"))
        self.assertEqual(shot.peaks, {"scene": 2.898, "shadow cull 0": 0.052, "tonemap": 0.727})

    def test_snapshot_from_before_settings_and_peaks(self):
        (shot,) = vl.read_snapshots([SNAPSHOT.split("; memory")[0]])
        self.assertEqual((shot.settings, shot.peaks), ("", {}))
        self.assertEqual(shot.passes["scene"], 2.170)

    def test_window(self):
        (window,) = vl.read_windows([WINDOW, SNAPSHOT])
        self.assertEqual((window.at_s, window.fps), (7.395, 41.0))

    def test_the_first_frames_of_a_flight_do_not_count(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "viper.log"
            log.write_text("\n".join(frame_line(i, 4.0) for i in range(vl.START_FRAMES + 2)))
            self.assertEqual(len(vl.read_frames(log)), 2)

    def test_frames_skip_the_start_and_a_missing_pass_costs_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "viper.log"
            log.write_text("\n".join([frame_line(0, 50.0, scene=40.0), "not a frame",
                                      frame_line(1, 4.0, scene=2.0, tonemap=0.1, clouds_light=1.0),
                                      frame_line(2, 6.0, scene=3.0, tonemap=0.1),
                                      frame_line(3, 5.0, scene=2.5, tonemap=0.1),
                                      # A series file has the same records without the log's prefix.
                                      '{"frame":4,"span_ms":5.0,"passes":[{"name":"tonemap","ms":0.1},'
                                      '{"name":"tonemap","ms":0.1}]}']))
            frames = vl.read_frames(log, 1)
        self.assertEqual([f.span_ms for f in frames], [4.0, 6.0, 5.0, 5.0])
        self.assertAlmostEqual(frames[3].passes["tonemap"], 0.2)
        measured = vl.measured_frames(frames)
        self.assertEqual(measured.frame, {"median": 5.0, "p99": 6.0})
        self.assertEqual(measured.passes["clouds light"], 0.0)
        self.assertEqual(measured.passes["scene"], 2.25)

    def test_row(self):
        measured = vl.measured_row({"total": {"median_ms": 5.0, "p95_ms": 6.0, "p99_ms": 7.0},
                                    "passes": [{"name": "scene", "median_ms": 2.0},
                                               {"name": "tonemap", "median_ms": 0.1}]})
        self.assertEqual(measured.frame, {"median": 5.0, "p99": 7.0})
        self.assertEqual(measured.passes, {"scene": 2.0, "tonemap": 0.1})


if __name__ == "__main__":
    unittest.main()
