#!/usr/bin/env python3
"""Tests for ab.py. Run: python3 -I tools/bench/test_ab.py"""
import argparse
import contextlib
import io
import json
import shlex
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ab  # noqa: E402
from viper_log import Measured  # noqa: E402

# Stands in for viper: writes what `--views` and a flight with `--spike-ms` leave behind. Its frame
# takes `--cost` ms, and it notes each start in `--journal`.
STUB = r'''
import json, sys
from pathlib import Path
a = sys.argv[1:]
opt = lambda name: a[a.index(name) + 1] if name in a else None
log_dir = Path(opt("--log-dir")); cost = float(opt("--cost"))
with open(opt("--journal"), "a") as journal:
    journal.write(" ".join(a) + "\n")
if opt("--fail") == log_dir.parent.name + "/" + log_dir.name:
    sys.exit(7)
if opt("--views"):
    out = Path(opt("--views-out"))
    rows = [{"camera": {"name": line.split()[0]}, "total": {"median_ms": cost, "p99_ms": cost + 1},
             "passes": [{"name": "scene", "median_ms": cost - 1}, {"name": "tonemap", "median_ms": 1.0}]}
            for line in Path(opt("--views")).read_text().splitlines() if not line.startswith("#")]
    (out / "rows.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
else:
    assert opt("--spike-ms") == "0.01"
    (log_dir / "viper-1.log").write_text("".join(
        '[ 1.0] [t= 1] WARN  render   spike: {"frame":%d,"span_ms":%.2f,"passes":[{"name":"scene","ms":%.2f}]}\n'
        % (i, cost, cost) for i in range(400)))
'''


def options(**changed):
    values = {"base": None, "passes": None, "stat": "median", "skip_frames": 300, "unsteady": 15.0}
    values.update(changed)
    return argparse.Namespace(**values)


def measured(frame, **passes):
    return Measured({"median": frame, "p99": frame * 2}, {n.replace("_", " "): ms for n, ms in passes.items()})


def rounds(per_round):
    """{round: {view: Measured}} from {view: [frame ms of each round]}; the scene is all but 1 ms."""
    count = len(next(iter(per_round.values())))
    return {r + 1: {view: measured(ms[r], scene=ms[r] - 1.0, tonemap=1.0) for view, ms in per_round.items()}
            for r in range(count)}


class Report(unittest.TestCase):
    def test_half_range_is_students_t(self):
        self.assertAlmostEqual(ab.half_range([1.0, 2.0, 3.0]), 4.303 / 3 ** 0.5, places=3)
        self.assertIsNone(ab.half_range([1.0]))
        self.assertEqual(ab.half_range([2.0, 2.0, 2.0, 2.0]), 0.0)

    def test_each_round_begins_with_another_program(self):
        self.assertEqual([ab.turns(["a", "b", "c"], r) for r in range(4)],
                         [["a", "b", "c"], ["b", "c", "a"], ["c", "a", "b"], ["a", "b", "c"]])

    def test_a_clear_difference_and_an_unclear_one(self):
        runs = {"old": rounds({"low": [5.00, 5.02, 4.98], "high": [8.00, 8.30, 7.80]}),
                "new": rounds({"low": [4.50, 4.51, 4.49], "high": [8.10, 7.90, 8.20]})}
        text = ab.report_text(runs, options())
        low = next(line for line in text.splitlines() if line.startswith("low"))
        self.assertEqual(low.split(), ["low", "5.00", "4.50", "-0.50", "0.02", "faster"])
        high = next(line for line in text.splitlines() if line.startswith("high"))
        self.assertEqual(high.split()[:4], ["high", "8.03", "8.07", "+0.03"])
        self.assertNotIn("faster", high)
        self.assertNotIn("slower", high)
        self.assertIn("1 faster, 0 slower, 1 unclear of 2", text)
        self.assertIn("3 rounds (1 2 3)", text)
        scene = next(line for line in text.splitlines() if line.strip().startswith("scene"))
        self.assertEqual(scene.split()[1], "-0.23")  # the mean of -0.50 and +0.03
        self.assertNotIn("tonemap", text)  # did not move

    def test_a_view_whose_rounds_disagree_is_not_counted(self):
        runs = {"old": rounds({"calm": [5.0, 5.0, 5.0], "hit": [5.0, 5.1, 8.0]}),
                "new": rounds({"calm": [4.0, 4.0, 4.0], "hit": [4.0, 4.0, 4.0]})}
        text = ab.report_text(runs, options())
        hit = next(line for line in text.splitlines() if line.startswith("hit"))
        self.assertIn("unsteady: rounds 60 % apart, not counted", hit)
        self.assertIn("-1.00    0.00  1 faster, 0 slower, 0 unclear of 1", text)
        self.assertNotIn("unsteady", ab.report_text(runs, options(unsteady=70.0)).split("hit")[1].splitlines()[0])

    def test_passes_stat_and_base(self):
        runs = {"old": rounds({"v": [5.0, 5.0]}), "new": rounds({"v": [4.0, 4.0]})}
        self.assertIn("passes scene, ms", ab.report_text(runs, options(passes="scene")))
        self.assertIn("v                     4.00       3.00", ab.report_text(runs, options(passes="scene")))
        self.assertIn("v                     5.00       4.00", ab.report_text(runs, options(passes="sc*, tonemap")))
        self.assertIn("v                    10.00       8.00", ab.report_text(runs, options(stat="p99")))
        self.assertIn("v                     4.00       5.00     +1.00", ab.report_text(runs, options(base="new")))
        self.assertIn("no program is called x", ab.report_text(runs, options(base="x")))

    def test_one_round_and_one_program(self):
        one_round = {"old": rounds({"v": [5.0]}), "new": rounds({"v": [4.0]})}
        text = ab.report_text(one_round, options())
        self.assertIn("One round says nothing", text)
        self.assertIn("-1.00       ?", text)
        alone = ab.report_text({"old": rounds({"v": [5.0, 5.25, 5.5]})}, options())
        self.assertIn("apart", alone)
        self.assertIn("v                     5.25       0.50", alone)

    def test_only_rounds_and_views_that_every_program_has(self):
        runs = {"old": rounds({"v": [5.0, 5.0, 5.0], "only old": [1.0, 1.0, 1.0]}), "new": rounds({"v": [4.0, 4.0]})}
        text = ab.report_text(runs, options())
        self.assertIn("2 rounds (1 2); not in every program and left out: 3", text)
        self.assertNotIn("only old", text)


class Folders(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.stub = self.dir / "stub.py"
        self.stub.write_text(STUB)
        self.journal = self.dir / "journal.txt"
        (self.dir / "list.views").write_text("# two views\nlow --view 1,2,3,4,5\nhigh --view 1,2,9,4,5\n")
        (self.dir / "flights.txt").write_text("climb --air 1,2,3,4,5 --seconds 20  # through cloud\n")

    def tearDown(self):
        self.tmp.cleanup()

    def run_ab(self, *arguments):
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed), contextlib.redirect_stderr(printed):
            code = ab.main([str(a) for a in arguments])
        return code, printed.getvalue()

    def program(self, cost):
        return shlex.join([sys.executable, str(self.stub), "--cost", str(cost)])

    def test_run_takes_turns_and_keeps_everything_in_the_folder(self):
        out = self.dir / "out"
        code, printed = self.run_ab("run", out, "--variant", "old=" + self.program(5), "--variant",
                                    "new=" + self.program(4), "--views", self.dir / "list.views", "--flights",
                                    self.dir / "flights.txt", "--rounds", 2, "--", "--journal", self.journal)
        self.assertEqual(code, 0, printed)
        started = [("5" if "--cost 5" in line else "4") + (" views" if "--views" in line else " climb")
                   for line in self.journal.read_text().splitlines()]
        self.assertEqual(started, ["5 views", "4 views", "5 climb", "4 climb",
                                   "4 views", "5 views", "4 climb", "5 climb"])
        self.assertIn("--air 1,2,3,4,5 --seconds 20 --log-dir", self.journal.read_text())
        self.assertTrue((out / "new" / "2" / "rows.jsonl").exists())
        self.assertTrue((out / "old" / "1" / "climb" / "viper-1.log").exists())
        manifest = json.loads((out / "ab.json").read_text())
        self.assertEqual(list(manifest["variants"]), ["old", "new"])
        self.assertEqual((manifest["rounds"], manifest["views"]), (2, "list.views"))
        self.assertEqual((out / "list.views").read_text(), (self.dir / "list.views").read_text())
        report = (out / "report.txt").read_text()
        self.assertIn(report, printed)
        for line in ("low                   5.00       4.00     -1.00    0.00  faster",
                     "climb                 5.00       4.00     -1.00    0.00  faster",
                     "3 faster, 0 slower, 0 unclear of 3"):
            self.assertIn(line, report)
        again, printed = self.run_ab("report", out)
        self.assertEqual((again, printed), (0, report))

    def test_the_launcher_goes_in_front(self):
        launcher = self.dir / "launcher.py"
        launcher.write_text("import subprocess, sys\nopen(sys.argv[1], 'a').write('launched\\n')\n"
                            "sys.exit(subprocess.run(sys.argv[2:]).returncode)\n")
        code, printed = self.run_ab("run", self.dir / "out", "--variant", "only=" + self.program(5), "--views",
                                    self.dir / "list.views", "--rounds", 1, "--launcher",
                                    shlex.join([sys.executable, str(launcher), str(self.dir / "launched.txt")]),
                                    "--", "--journal", self.journal)
        self.assertEqual(code, 0, printed)
        self.assertEqual((self.dir / "launched.txt").read_text(), "launched\n")

    def test_a_failed_run_stops_everything(self):
        out = self.dir / "out"
        code, printed = self.run_ab("run", out, "--variant", "old=" + self.program(5), "--variant",
                                    "new=" + self.program(4), "--views", self.dir / "list.views", "--rounds", 3,
                                    "--", "--journal", self.journal, "--fail", "old/2")
        self.assertEqual(code, 1)
        self.assertIn("exit 7: stopped here", printed)
        self.assertEqual(len(self.journal.read_text().splitlines()), 4)  # round 2 begins with `new`, then `old` fails
        self.assertFalse((out / "report.txt").exists())
        code, printed = self.run_ab("report", out)
        self.assertEqual(code, 0)
        self.assertIn("1 round (1); not in every program and left out: 2", printed)

    def test_results_are_never_written_over(self):
        out = self.dir / "out"
        out.mkdir()
        (out / "something").write_text("kept")
        code, printed = self.run_ab("run", out, "--variant", "old=" + self.program(5), "--views",
                                    self.dir / "list.views")
        self.assertEqual(code, 2)
        self.assertIn("is not empty", printed)
        self.assertFalse(self.journal.exists())

    def test_what_run_needs(self):
        for arguments, said in ((["--variant", "old=x"], "nothing to run"),
                                (["--variant", "no command", "--views", self.dir / "list.views"], "NAME=COMMAND"),
                                (["--variant", "a/b=x", "--views", self.dir / "list.views"], "NAME=COMMAND")):
            code, printed = self.run_ab("run", self.dir / "new", *arguments)
            self.assertEqual(code, 2)
            self.assertIn(said, printed)
        code, printed = self.run_ab("run", self.dir / "new", "--variant", f"old={self.dir}/no-such-program",
                                    "--views", self.dir / "list.views")
        self.assertEqual(code, 1)
        self.assertIn("no-such-program (No such file or directory): stopped here", printed)

    def test_runs_made_some_other_way(self):
        for name, cost in (("nt-old-2", 5.0), ("nt-old-10", 5.2), ("nt-new-2", 4.0), ("nt-new-10", 4.2),
                           ("nt-new-11", 9.0)):
            (self.dir / name).mkdir()
            (self.dir / name / "rows.jsonl").write_text(json.dumps(
                {"camera": {"name": "v"}, "total": {"median_ms": cost, "p99_ms": cost}, "passes": []}) + "\n")
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/nt-old-*", "--runs",
                                    f"new={self.dir}/nt-new-*")
        self.assertEqual(code, 0, printed)
        self.assertIn("2 rounds (2 10); not in every program and left out: 11", printed)
        self.assertIn("v                     5.10       4.10     -1.00    0.00  faster", printed)

    def test_a_single_log_is_one_flight(self):
        for name, cost in (("old.0", 5.0), ("old.1", 5.0), ("new.0", 4.5), ("new.1", 4.5)):
            (self.dir / name).write_text("".join(
                'spike: {"frame":%d,"span_ms":%.1f,"passes":[]}\n' % (i, 99.0 if i < 300 else cost)
                for i in range(600)))
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/old.*", "--runs", f"new={self.dir}/new.*")
        self.assertIn("flight                5.00       4.50     -0.50    0.00  faster", printed)
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/old.*", "--skip-frames", 0, "--stat", "p99")
        self.assertIn("flight               99.00", printed)

    def test_what_report_needs(self):
        self.assertEqual(self.run_ab("report")[0], 2)
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/none-*")
        self.assertEqual(code, 2)
        self.assertIn("nothing measured was found for old", printed)


if __name__ == "__main__":
    unittest.main()
