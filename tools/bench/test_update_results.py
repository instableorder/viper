#!/usr/bin/env python3
"""Tests for update_results.py. Run: python3 -I tools/bench/test_update_results.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import update_results as ur  # noqa: E402

README = f"intro\n\n{ur.BEGIN}\n{ur.END}\n\nafter\n"


def row(commit="abc1234", camera="final-03l", p50=1.5, **extra):
    r = {
        "schema": 1, "commit": commit, "gpu": "Test | GPU", "driver": "1.2", "theatre": "nellis-test",
        "mode": "flat", "validation": False,
        "camera": {"name": camera, "air": "1,2,3,4,5", "confirmed": False},
        "resolution": {"width": 2560, "height": 1440, "views": 1, "msaa": 4, "render_scale": 1.0},
        "fixed": {}, "run": {"settle_frames": 30, "warmup_frames": 120, "frames": 600},
        "total": {"median_ms": p50, "p95_ms": 2.0},
        "passes": [{"name": "terrain", "median_ms": p50, "p95_ms": 2.0, "draws": 3, "triangles": 5000,
                    "dispatch_groups": 0}],
        "terrain": {"drawn": 10, "resident": 20, "pending": 0},
        "validation_messages": {"warnings": 0, "errors": 0},
    }
    r.update(extra)
    return r


class UpdateResults(unittest.TestCase):
    def test_line_states_the_identity_columns(self):
        line = ur.table_line(row())
        for part in ("abc1234", "Test \\| GPU", "nellis-test", "final-03l (unconfirmed)", "2560x1440", "4x",
                     "1.500 / 2.000", "terrain 1.500 / 2.000", "3 draws, 5k tris"):
            self.assertIn(part, line)

    def test_same_key_replaces_other_keys_append(self):
        out = ur.merge(README, [row(p50=1.5), row(commit="def5678"), row(camera="overhead")])
        self.assertEqual(out.count("\n| abc1234"), 2)
        out = ur.merge(out, [row(p50=9.0)])  # re-run of the same commit and camera
        self.assertEqual(out.count("\n| abc1234"), 2)
        replaced = [ln for ln in out.splitlines() if ln.startswith("| abc1234") and "final-03l" in ln]
        self.assertEqual(len(replaced), 1)
        self.assertIn("9.000 / 2.000", replaced[0])
        self.assertTrue(out.startswith("intro\n") and out.endswith("after\n"))

    def test_scale_is_part_of_the_key(self):
        half = {"width": 2560, "height": 1440, "views": 1, "msaa": 4, "render_scale": 0.5}
        out = ur.merge(README, [row(), row(resolution=half)])
        lines = [ln for ln in out.splitlines() if ln.startswith("| abc1234")]
        self.assertEqual(len(lines), 2)

    def test_busy_frames_show_in_counts(self):
        run = {"settle_frames": 30, "warmup_frames": 120, "frames": 600, "busy_frames": 5}
        self.assertIn("5 busy frames", ur.table_line(row(run=run)))
        self.assertNotIn("busy frames", ur.table_line(row()))

    def test_gpu_memory_shows_and_marks_a_full_gpu(self):
        line = ur.table_line(row(memory={"used_mb": 1900, "least_left_mb": 20000}))
        self.assertIn("1900 MB GPU memory, 20000 MB left", line)
        self.assertNotIn("not a baseline", line)
        self.assertIn("not a baseline", ur.table_line(row(memory={"used_mb": 7000, "least_left_mb": -5})))

    def test_vr_row_states_rate_and_late_frames(self):
        line = ur.table_line(row(mode="vr", vr={"target_hz": 75.0, "runtime_period_ms": 13.33, "frames": 600,
                                               "late_frames": 2, "missed_periods": 3}))
        self.assertIn("vr 75 Hz", line)
        self.assertIn("2 late of 600 frames", line)
        self.assertNotIn("eye mask", line)
        vr = {"target_hz": 75.0, "runtime_period_ms": 22.22, "frames": 600, "late_frames": 0, "missed_periods": 0}
        self.assertIn("BELOW", ur.table_line(row(mode="vr", vr={**vr, "frame_interval_ms": 26.67})))
        self.assertNotIn("BELOW", ur.table_line(row(mode="vr", vr={**vr, "frame_interval_ms": 13.33})))
        masked = row(mode="vr", vr={"target_hz": 75.0, "runtime_period_ms": 13.33, "frames": 600,
                                    "late_frames": 2, "missed_periods": 3, "eye_mask": True})
        self.assertIn("vr 75 Hz, eye mask", ur.table_line(masked))

    def test_stress_row_states_scene_and_knob_and_never_replaces_the_baseline(self):
        stress = {"scene": "vegas", "scene_hash": "00ff00ff00ff00ff", "buildings": 98765, "ribbon_chunks": 4321,
                  "trees": 1000000, "tree_distance_m": 5000.0, "unique_visible": 1500,
                  "instanced_visible": 250000, "indirect_count": True}
        line = ur.table_line(row(stress=stress))
        for part in ("flat, stress vegas (trees to 5000 m)", "98765 buildings", "1000000 trees loaded",
                     "1500 unique and 250000 instanced kept", "00ff00ff00ff00ff"):
            self.assertIn(part, line)
        self.assertNotIn("no drawIndirectCount", line)
        self.assertIn("trees unlimited", ur.table_line(row(stress={**stress, "tree_distance_m": 0.0})))
        self.assertIn("no drawIndirectCount", ur.table_line(row(stress={**stress, "indirect_count": False})))
        # Same commit, GPU and camera: the baseline, the stress row and a row with another knob are three lines.
        out = ur.merge(README, [row(), row(stress=stress), row(stress={**stress, "tree_distance_m": 2000.0})])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 3)

    def test_stress_row_states_the_size_limit_only_when_on(self):
        stress = {"scene": "vegas", "scene_hash": "00ff00ff00ff00ff", "buildings": 1, "ribbon_chunks": 1,
                  "trees": 1, "tree_distance_m": 5000.0, "unique_visible": 1, "instanced_visible": 1,
                  "indirect_count": True}
        limited = {**stress, "min_pixels": 2.5}
        self.assertIn("stress vegas (trees to 5000 m, min 2.5 px)", ur.table_line(row(stress=limited)))
        # A row recorded before the field existed reads as one with the limit off.
        self.assertEqual(ur.table_line(row(stress=stress)), ur.table_line(row(stress={**stress, "min_pixels": 0.0})))
        out = ur.merge(README, [row(stress=stress), row(stress=limited)])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 2)

    def test_shadow_switches_and_the_sun_are_part_of_the_key(self):
        stress = {"scene": "vegas", "scene_hash": "00ff00ff00ff00ff", "buildings": 1, "ribbon_chunks": 1,
                  "trees": 1, "tree_distance_m": 5000.0, "unique_visible": 1, "instanced_visible": 1,
                  "indirect_count": True}
        shadows = {"trees": False, "freeze": False, "size": 2048, "levels": 6, "strength": 0.75,
                   "sun_elevation_deg": 43.21, "format": "D16", "building_casters": [1, 2, 3, 4, 5, 6],
                   "tree_casters": [0, 0, 0, 0, 0, 0]}

        def shadowed(**changed):
            return row(stress={**stress, "shadows": {**shadows, **changed}})

        line = ur.table_line(shadowed())
        for part in ("shadows (2048, 6 levels, strength 0.75)", "sun 43.2 deg, D16",
                     "1/2/3/4/5/6 buildings"):
            self.assertIn(part, line)
        self.assertIn("trees, frozen)", ur.table_line(shadowed(trees=True, freeze=True)))
        self.assertIn("strength 0.75, far casters 3 texels, frozen)",
                      ur.table_line(shadowed(far_texels=3.0, freeze=True)))
        self.assertEqual(ur.table_line(shadowed(far_texels=1.0)), line)  # the default, as before the field
        low = {"utc_days_j2000": 9784.1125}
        self.assertIn("at 2026-10-15T14:42", ur.table_line(row(fixed=low)))
        self.assertEqual(ur.table_line(row(fixed={"utc_days_j2000": 9784.270833})), ur.table_line(row()))
        rows = [row(stress=stress), shadowed(), shadowed(freeze=True), shadowed(trees=True), shadowed(size=4096),
                shadowed(levels=4), shadowed(strength=1.0), shadowed(far_texels=2.0), shadowed(view_cull=True), row(stress=stress, fixed=low)]
        out = ur.merge(README, rows)
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), len(rows))

    def test_terrain_density_other_than_the_default_is_its_own_line(self):
        def terrain(lod, cells=None):
            t = {"drawn": 10, "resident": 20, "pending": 0, "lod_pixels": lod}
            if cells is not None:
                t["range_cells"] = cells
            return t

        # The requested value saturates at kMinCells: state what was drawn.
        self.assertIn("flat, terrain lod 6 px (320 cells)",
                      ur.table_line(row(terrain=terrain(6.0, 320.0))))
        self.assertIn("flat, terrain lod 6 px", ur.table_line(row(terrain=terrain(6.0))))
        self.assertEqual(ur.table_line(row(terrain=terrain(3.0))), ur.table_line(row()))
        out = ur.merge(README, [row(), row(terrain=terrain(6.0)), row(terrain=terrain(1.5))])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 3)

    def test_terrain_mesh_other_than_the_default_is_its_own_line(self):
        def terrain(mesh, error=1.0):
            return {"drawn": 10, "resident": 20, "pending": 0, "lod_pixels": 3.0, "mesh": mesh,
                    "mesh_pixels": error, "triangles": 1000}

        self.assertEqual(ur.table_line(row(terrain=terrain("adaptive"))), ur.table_line(row()))
        self.assertIn("flat, terrain mesh fixed |", ur.table_line(row(terrain=terrain("fixed", 2.0))))
        self.assertIn("flat, terrain mesh error 2 px |", ur.table_line(row(terrain=terrain("adaptive", 2.0))))
        out = ur.merge(README, [row(), row(terrain=terrain("fixed")), row(terrain=terrain("adaptive", 2.0))])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 3)

    def test_simple_trees_other_than_the_default_are_their_own_line(self):
        stress = {"scene": "vegas", "scene_hash": "00ff00ff00ff00ff", "buildings": 1, "ribbon_chunks": 1,
                  "trees": 1, "tree_distance_m": 5000.0, "unique_visible": 1, "instanced_visible": 5,
                  "indirect_count": True}
        default = {**stress, "tree_far_pixels": 8.0, "instanced_far": 4}
        self.assertIn("(trees to 5000 m)", ur.table_line(row(stress=default)))
        self.assertIn("5 instanced kept, 4 of them simple", ur.table_line(row(stress=default)))
        self.assertIn("(trees to 5000 m, simple trees under 16 px)",
                      ur.table_line(row(stress={**default, "tree_far_pixels": 16.0})))
        self.assertIn("(trees to 5000 m, no simple trees)",
                      ur.table_line(row(stress={**stress, "tree_far_pixels": 0.0})))

    def test_sweep_row_names_both_ends_and_never_replaces_the_static_line(self):
        sweep = {"from": {"name": "final-03l"}, "to": {"name": "overhead"}, "frames": 600}
        self.assertIn("sweep final-03l -> overhead (600 frames) (unconfirmed)",
                      ur.table_line(row(sweep=sweep)))
        out = ur.merge(README, [row(), row(sweep=sweep)])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 2)
        # The frame count sets the camera's distance per frame: a longer
        # sweep over the same pair is a different workload, not a re-run.
        out = ur.merge(README, [row(sweep=sweep), row(sweep={**sweep, "frames": 6000})])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 2)

    def test_clouds_row_states_its_knobs_and_each_setting_is_its_own_line(self):
        clouds = {"quality": "crude", "march_scale": 0.5, "steps": 24, "coverage": 0.5,
                  "march_width": 1280, "march_height": 720}
        line = ur.table_line(row(clouds=clouds))
        self.assertIn("flat, clouds crude (scale 0.5, 24 steps, coverage 0.5, march 1280x720)", line)
        self.assertNotIn("clouds", ur.table_line(row()))
        out = ur.merge(README, [row(), row(clouds=clouds), row(clouds={**clouds, "steps": 48}),
                                row(clouds={**clouds, "quality": "target", "steps": 64})])
        self.assertEqual(len([ln for ln in out.splitlines() if ln.startswith("| abc1234")]), 4)

    def test_clouds_row_of_the_searching_march_states_its_sample_limit(self):
        clouds = {"quality": "target", "march_scale": 0.5, "max_samples": 128, "coverage": 0.4,
                  "offset": "off", "march_width": 1087, "march_height": 1087}
        self.assertIn("flat, clouds target (scale 0.5, at most 128 samples, coverage 0.4, "
                      "offset off, march 1087x1087)", ur.table_line(row(clouds=clouds)))

    def test_clouds_row_states_its_field(self):
        clouds = {"quality": "target", "march_scale": 0.55, "max_samples": 1024, "coverage": 0.1,
                  "field": "small", "march_width": 1195, "march_height": 1195}
        self.assertIn("flat, clouds target, small (scale 0.55, at most 1024 samples, "
                      "coverage 0.1, march 1195x1195)", ur.table_line(row(clouds=clouds)))

    def test_clouds_row_states_its_sky(self):
        clouds = {"quality": "target", "march_scale": 0.82, "max_samples": 128,
                  "sky": "decks,seed=3", "march_width": 1312, "march_height": 738}
        self.assertIn("flat, clouds target, decks,seed=3 (scale 0.82, at most 128 samples, "
                      "march 1312x738)", ur.table_line(row(clouds=clouds)))

    def test_clouds_step_offset_is_in_the_key_only_when_not_the_worlds(self):
        clouds = {"quality": "crude", "march_scale": 0.5, "steps": 24, "coverage": 0.5,
                  "march_width": 1280, "march_height": 720}
        self.assertEqual(ur.table_line(row(clouds=clouds)),
                         ur.table_line(row(clouds={**clouds, "offset": "world"})))
        self.assertIn("coverage 0.5, offset fixed, march 1280x720)",
                      ur.table_line(row(clouds={**clouds, "offset": "fixed"})))

    def test_new_style_row_shows_span_and_unattributed_min(self):
        # Unattributed is <= 0 by construction; its minimum (the largest
        # double-count) is the anomaly tail, not its max.
        r = row(total={"median_ms": 1.5, "p95_ms": 2.0, "p99_ms": 2.5, "max_ms": 3.0},
                span_ms={"median_ms": 2.0, "p95_ms": 2.5, "p99_ms": 2.8, "max_ms": 3.2},
                unattributed_ms={"median_ms": -0.1, "p95_ms": -0.05, "p99_ms": -0.2,
                                 "max_ms": 0.0, "min_ms": -0.7})
        line = ur.table_line(r)
        self.assertIn("1.500 / 2.000 / 2.500 / 3.000", line)  # total p50/p95/p99/max
        self.assertIn("2.000 / 3.200, -0.700 / 0.000", line)  # span p50/max, unattributed min/max
        # Old rows without the new fields still render (empty span cell).
        self.assertIn("| abc1234", ur.table_line(row()))

    def test_markers_are_required(self):
        with self.assertRaises(ValueError):
            ur.merge("nothing", [row()])


if __name__ == "__main__":
    unittest.main()
