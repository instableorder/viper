#!/usr/bin/env python3
"""Tests for flight_report.py. Run: python3 -I tools/bench/test_flight_report.py"""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flight_report as fr  # noqa: E402

SETTINGS = ("render scale 1.00, headset sharp to {sharp}, msaa 4, terrain 4.0 px, houses from 0.5 px, "
            "clouds target at 0.82, close 0.50, far 320 steps")


def line(at, channel, text, level="INFO"):
    return f"[{at:9.3f}] [t={int(at * 400):10d}] {level:5} {channel:8} {text}"


def look(at, scene, far=2.0, sharp="1.00"):
    """The line with the GPU's times: 1.5 ms beside the scene and the far clouds."""
    passes = (f"display (mfd_l) 0.100 stress cull 0.100 shadow cull 0 0.200 scene {scene:.3f} clouds far {far:.3f} "
              "clouds far keep 0.500 tonemap 0.300 tonemap 0.300")
    return line(at, "render", f"gpu {scene + far + 1.5:.2f} ms: {passes}; terrain 5 drawn; memory 1 MB used, "
                              f"2 MB left; settings: {SETTINGS.format(sharp=sharp)}; peak since last line: "
                              f"scene {scene + 1:.3f} clouds far 2.500")


def rate(at, fps):
    return line(at, "perf", f"400.0 ticks/s, tick mean 0.010 ms p99 0.020 max 0.050 | {fps:.1f} fps, frame mean "
                            "13.33 ms p99 14.00 max 20.00 | dropped ticks 0")


def headset_log(changes, command="viper --vr --air 1,2,3,4,5", says_rate=True):
    """200 s: worn from 10 to 100 s and from 130 s on. A look every 5 s: 6 ms worn, but 9.5 ms at 60 s; 75 fps but
    60 in the 5 s up to 62.5 s, and what is left of a window as the program quits."""
    lines = [line(0, "session", "viper 0.1.0 (Release build, Linux-clang-x86_64), started 2026-12-30 02:45:00"),
             line(0, "session", f"command line: {command}"),
             line(0.1, "xr", "runtime SteamVR/OpenXR 2.19.7, headset 'SteamVR/OpenXR : lighthouse'"),
             line(0.8, "xr", "eye image 3560x3560 recommended (max 8192x8192)"),
             line(0.9, "xr", "session created: 2 eye swapchains of 3 images, 3560x3560, format 43"),
             line(1.7, "xr", "session ready"), line(10, "xr", "session visible"), line(10, "xr", "session focused"),
             line(100, "xr", "session visible"), line(100, "xr", "session synchronized"),
             line(130, "xr", "session visible"), line(130, "xr", "session focused"),
             line(150, "app", "MARK 1 by the user; ms of the latest frames: 6.0 6.1", "WARN")]
    for at in range(5, 200, 5):
        worn = 10 <= at <= 100 or at >= 130
        lines.append(look(at, 2.5 if worn else 0.2, 5.5 if at == 60 else 2.0 if worn else 0.1,
                          "0.70" if at >= 150 else "1.00"))
        lines.append(rate(at + 2.5, 60.0 if at == 60 else 75.0))
    lines += [line(at, "xr", text, "WARN") for at, text in changes]
    lines.append(rate(199.0, 20.0))
    lines.append(line(200, "app", "quit: 15000 frames, tick 80000"))
    if says_rate:
        lines.append(line(200, "xr", "3 of 9000 frames late, 5 periods missed (0.1 %) at 75.0 Hz (the runtime says "
                                     "90.0)"))
    return sorted(lines, key=lambda text: float(text[1:10]))


DROP = [(58.0, "a frame only every 26.7 ms from here (2 periods); gpu 9.6 ms"),
        (61.0, "a frame every 13.3 ms again; gpu 7.0 ms")]


class FlightReport(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def flight(self, lines, name="viper-20261230-024500.log", hz=None, after=15.0):
        path = self.dir / name
        path.write_text("\n".join(lines) + "\n")
        return fr.read_flight(path, hz, after)

    def test_only_the_time_in_the_headset_counts(self):
        flight = self.flight(headset_log(DROP))
        self.assertEqual(flight.counted, [(25.0, 100.0), (145.0, 200.0)])  # from 15 s after it was put on
        self.assertAlmostEqual(flight.minutes, 130 / 60)
        self.assertEqual(len(flight.shots), 16 + 11)
        self.assertEqual(len(flight.windows), 14 + 10)  # those whose 5 s all count, and are 5 s
        self.assertEqual(min(s.total_ms for s in flight.shots), 6.0)
        self.assertEqual((flight.headset, flight.eye, flight.hz), ("SteamVR/OpenXR : lighthouse", "3560x3560", 75.0))
        self.assertEqual(flight.marks, [150.0])

    def test_the_report(self):
        text = "\n".join(fr.report(self.flight(headset_log(DROP))))
        for part in ("viper-20261230-024500.log: 2026-12-30 02:45:00, 3.3 min, 2.2 of them in the headset "
                     "(SteamVR/OpenXR : lighthouse, 75 Hz, 3560x3560 per eye), desktop window on",
                     "settings: render scale 1.00, headset sharp to 1.00,",
                     "settings from 2:30: render scale 1.00, headset sharp to 0.70,",
                     "GPU time, ms: 27 looks, one every 5 s",
                     "whole frame      6.00           6.00    9.50",
                     "scene            2.50           2.50    2.50",
                     "clouds           2.50           2.50    6.00",
                     "city             0.30           0.30    0.30",  # its cull and `shadow cull 0`
                     "rest             0.70           0.70    0.70",
                     "heaviest at 1:00, 9.50: clouds far 5.50, scene 2.50, tonemap 0.60, clouds far keep 0.50",
                     "longest single passes: scene 3.50, clouds far 2.50",
                     "Frame rate: 23 of 24 windows of 5 s held 75 Hz; 75 of 9000 frames missed (0.8 %)",
                     "the rate dropped 1 times, 3 s in all; GPU time as it dropped: typical 9.6, least 9.6 ms",
                     "Marked by the pilot at 2:30",
                     "     1     6.00   9.50     2.50   2.50   0.30   0.70         60.0      0",
                     "     0     6.00   6.00     2.50   2.50   0.30   0.70         75.0      1"):
            self.assertIn(part, text)

    def test_a_drop_lasts_until_the_rate_is_back_or_the_headset_comes_off(self):
        def down(at, ms, periods, gpu):
            return at, f"a frame only every {ms} ms from here ({periods} periods); gpu {gpu} ms"

        still_low = self.flight(headset_log(DROP[:1] + [down(90.0, 40.0, 3, 12.0)]))
        self.assertEqual(still_low.drops(), [(58.0, 100.0, 9.6)])
        twice = self.flight(headset_log(DROP + [down(160.0, 26.7, 2, 10.1)]))
        self.assertEqual(twice.drops(), [(58.0, 61.0, 9.6), (160.0, 200.0, 10.1)])
        unworn = self.flight(headset_log([down(110.0, 26.7, 2, 1.0)]))
        self.assertEqual(unworn.drops(), [])

    def test_the_runtime_changing_its_rate_as_the_headset_is_put_on_is_no_drop(self):
        put_on = [(130.03, "a frame only every 26.7 ms from here (2 periods); gpu 1.2 ms"),
                  (130.2, "a frame every 13.3 ms again; gpu 6.1 ms")]
        flight = self.flight(headset_log(put_on))
        self.assertEqual(flight.drops(), [])
        self.assertNotIn("the rate dropped", "\n".join(fr.report(flight)))

    def test_the_wording_of_older_logs(self):
        # SteamVR took the headset for one of 90 Hz then: 11.1 ms was its own rate.
        old = [(58.0, "the runtime's frame period is now 22.2 ms, was 11.1; gpu 9.1 ms"),
               (59.0, "the runtime's frame period is now 33.3 ms, was 22.2; gpu 9.4 ms"),
               (61.5, "the runtime's frame period is now 11.1 ms, was 33.3; gpu 6.0 ms")]
        self.assertEqual(self.flight(headset_log(old)).drops(), [(58.0, 61.5, 9.1)])

    def test_the_rate_from_the_command_line_and_the_window(self):
        unknown = self.flight(headset_log(DROP, says_rate=False))
        text = "\n".join(fr.report(unknown))
        self.assertIn("The log does not say the headset's rate: give --hz", text)
        self.assertNotIn("Frame rate:", text)
        self.assertNotIn("missed_percent", fr.summary(unknown))
        given = self.flight(headset_log(DROP, command="viper --vr --no-mirror", says_rate=False), hz=75.0)
        self.assertIn("desktop window off", fr.report(given)[0])
        self.assertEqual(fr.summary(given)["missed_percent"], 0.8)

    def test_a_flat_screen_counts_all_of_it(self):
        lines = [line(0, "session", "viper 0.1.0 (Release build), started 2026-12-30 03:24:48"),
                 line(0, "session", "command line: viper --two-eyes --seconds 20")]
        lines += [look(at, 2.0) for at in (5, 10, 15, 20)] + [rate(7.5, 140.0)]
        flight = self.flight(lines, after=3.0)
        text = "\n".join(fr.report(flight))
        self.assertIn("0.3 min, flat screen", text)
        self.assertIn("GPU time, ms: 4 looks", text)
        self.assertNotIn("Frame rate", text)
        self.assertNotIn("lowest fps", text)
        self.assertEqual(fr.summary(flight)["headset"], "")

    def test_a_log_without_a_look(self):
        flight = self.flight([line(0, "session", "viper 0.1.0, started 2026-12-30 03:00:00"), line(2, "app", "quit")])
        self.assertIn("no look at the GPU that counts", fr.report(flight)[-1])
        self.assertNotIn("gpu_typical", fr.summary(flight))

    def test_the_list_keeps_one_line_per_flight(self):
        first = self.dir / "viper-20261230-024500.log"
        first.write_text("\n".join(headset_log(DROP)) + "\n")
        second = self.dir / "viper-20261229-154732.log"
        earlier = "\n".join(headset_log([], command="viper --vr --no-mirror")).replace("12-30 02:45", "12-29 15:47")
        second.write_text(earlier + "\n")
        listed = self.dir / "flights.jsonl"
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            self.assertEqual(fr.main([str(first), "--list", str(listed)]), 0)
            self.assertEqual(fr.main([str(second), str(first), "--list", str(listed)]), 0)
        flights = [json.loads(text) for text in listed.read_text().splitlines()]
        self.assertEqual([f["log"] for f in flights], [second.name, first.name])  # by start, each once
        self.assertEqual(flights[1], {
            "log": first.name, "started": "2026-12-30 02:45:00", "minutes": 2.2,
            "headset": "SteamVR/OpenXR : lighthouse", "hz": 75.0, "window": True,
            "settings": SETTINGS.format(sharp="0.70"), "gpu_typical": 6.0, "gpu_most": 9.5, "scene": 2.5,
            "clouds": 2.5, "city": 0.3, "missed_percent": 0.8, "times_down": 1, "seconds_lower": 3})
        table = printed.getvalue().split("started ")[-1].splitlines()
        self.assertEqual(table[0].split()[:11], ["min", "typical", "most", "scene", "clouds", "city", "missed", "%",
                                                 "drops", "s", "lower", "window"][:11])
        self.assertEqual(table[1].split()[:12], ["2026-12-29", "15:47", "2.2", "6.00", "9.50", "2.50", "2.50", "0.30",
                                                 "0.8", "0", "0", "off"])
        self.assertEqual(table[2].split()[8:12], ["0.8", "1", "3", "on"])
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            self.assertEqual(fr.main(["--list", str(listed)]), 0)
        self.assertEqual(printed.getvalue().splitlines()[1:], table[1:])

    def test_recorded_stretches(self):
        def frame(i, far, missed=0):
            return json.dumps({"frame": i, "span_ms": 4 + far, "at_s": i / 75, "missed": missed, "seen": f"--view {i}",
                               "passes": [{"name": "scene", "ms": 2.0}, {"name": "clouds far", "ms": far}]})

        log = self.dir / "viper-1.log"
        self.assertEqual(fr.recorded(log), [])
        frames = [frame(i, 2.0 if i < 1200 else 3.5, int(i == 1225)) for i in range(1000, 1300)]
        frames += [frame(i, 1.0 if i != 5100 else 9.0) for i in range(5000, 5300)] + ['{"frame": 53']
        (self.dir / "viper-1-frames.jsonl").write_text("\n".join(frames))
        self.assertEqual(fr.recorded(log)[1:], [
            "Recorded frame by frame (viper-1-frames.jsonl)",
            "  0:13 for 4.0 s: 300 frames, 1 missed; GPU typical 6.00, most 7.50 ms",
            "    first second 6.00 ms, before the first late frame 7.50: clouds far +1.50",
            "    heaviest frame, 7.50 ms: --view 1200",
            "  1:06 for 4.0 s: 300 frames, 0 missed; GPU typical 5.00, most 13.00 ms",
            "    first second 5.00 ms, heaviest 5.00: nothing grew",
            "    heaviest frame, 13.00 ms: --view 5100"])

    def test_nothing_to_do(self):
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(fr.main([]), 2)


if __name__ == "__main__":
    unittest.main()
