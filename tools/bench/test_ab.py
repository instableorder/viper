#!/usr/bin/env python3
"""Tests for ab.py. Run: python3 -I tools/bench/test_ab.py"""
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
from viper_log import START_FRAMES, Measured  # noqa: E402

# Stands in for viper: writes what `--views` and a flight with `--spike-ms` leave behind. Its frame
# takes `--cost` ms, and it notes each start in `--journal`. `--fail PROGRAM/ROUND` fails there after
# the first view is written, as viper does when a later view never settles.
STUB = r'''
import json, sys
from pathlib import Path
a = sys.argv[1:]
opt = lambda name: a[a.index(name) + 1] if name in a else None
log_dir = Path(opt("--log-dir")); cost = float(opt("--cost"))
with open(opt("--journal"), "a") as journal:
    journal.write(" ".join(a) + "\n")
fails = opt("--fail") == log_dir.parent.name + "/" + log_dir.name
if opt("--views"):
    out = Path(opt("--views-out"))
    rows = [{"camera": {"name": line.split()[0]}, "total": {"median_ms": cost, "p99_ms": cost + 1},
             "passes": [{"name": "scene", "median_ms": cost - 1}, {"name": "tonemap", "median_ms": 1.0}]}
            for line in Path(opt("--views")).read_text().splitlines() if not line.startswith("#")]
    (out / "rows.jsonl").write_text("".join(json.dumps(r) + "\n" for r in (rows[:1] if fails else rows)))
else:
    assert opt("--spike-ms") == "0.01"
    (log_dir / "viper-1.log").write_text("".join(
        '[ 1.0] [t= 1] WARN  render   spike: {"frame":%d,"span_ms":%.2f,"passes":[{"name":"scene","ms":%.2f}]}\n'
        % (i, cost, cost) for i in range(400)))
sys.exit(7 if fails else 0)
'''


def measured(frame, **passes):
    return Measured({"median": frame, "p99": frame * 2}, {n.replace("_", " "): ms for n, ms in passes.items()})


def rounds(per_round):
    """{round: {view: Measured}} from {view: [frame ms of each round]}; the scene is all but 1 ms."""
    count = len(next(iter(per_round.values())))
    return {r + 1: {view: measured(ms[r], scene=ms[r] - 1.0, tonemap=1.0) for view, ms in per_round.items()}
            for r in range(count)}


def line_of(text, start):
    return next(line for line in text.splitlines() if line.strip().startswith(start))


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
        text = ab.report_text(runs)
        self.assertEqual(line_of(text, "low").split(), ["low", "5.00", "4.50", "-0.50", "0.02", "faster"])
        self.assertEqual(line_of(text, "high").split(), ["high", "8.03", "8.07", "+0.03", "1.00"])
        # The rounds' means over both views are -0.20, -0.455 and -0.045: the round is what is repeated.
        # Taken as six separate differences the range would be 0.41.
        self.assertEqual(line_of(text, "all steady ones").split()[3:],
                         ["-0.23", "0.51", "1", "faster,", "0", "slower,", "1", "unclear", "of", "2"])
        self.assertEqual(line_of(text, "scene").split(), ["scene", "-0.23", "0.51"])
        self.assertIn("3 rounds (1 2 3)", text)
        self.assertNotIn("tonemap", text)  # did not move

    def test_a_view_whose_rounds_disagree_is_not_counted(self):
        runs = {"old": rounds({"calm": [5.0, 5.0, 5.0], "hit": [5.0, 5.1, 8.0], "hit new": [4.0, 4.0, 4.0]}),
                "new": rounds({"calm": [4.0, 4.0, 4.0], "hit": [4.0, 4.0, 4.0], "hit new": [3.0, 3.0, 3.9]})}
        text = ab.report_text(runs)
        self.assertIn("unsteady: rounds 60 % apart, not counted", line_of(text, "hit  "))
        self.assertIn("unsteady: rounds 30 % apart, not counted", line_of(text, "hit new"))
        self.assertEqual(line_of(text, "all steady ones").split()[3:5], ["-1.00", "0.00"])
        self.assertIn("1 faster, 0 slower, 0 unclear of 1", text)
        self.assertNotIn("unsteady", ab.report_text(runs, unsteady_percent=70.0))

    def test_passes_stat_and_base(self):
        runs = {"old": rounds({"v": [5.0, 5.0]}), "new": rounds({"v": [4.0, 4.0]})}
        self.assertIn("passes scene, ms", ab.report_text(runs, passes="scene"))
        self.assertEqual(line_of(ab.report_text(runs, passes="scene"), "v ").split()[:3], ["v", "4.00", "3.00"])
        self.assertEqual(line_of(ab.report_text(runs, passes="sc*, tonemap"), "v ").split()[:3], ["v", "5.00", "4.00"])
        self.assertEqual(line_of(ab.report_text(runs, stat="p99"), "v ").split()[:3], ["v", "10.00", "8.00"])
        self.assertEqual(line_of(ab.report_text(runs, base="new"), "v ").split()[:4], ["v", "4.00", "5.00", "+1.00"])
        self.assertIn("no program is called x", ab.report_text(runs, base="x"))

    def test_a_third_program_is_compared_with_the_first_too(self):
        runs = {"old": rounds({"v": [5.0, 5.0]}), "new": rounds({"v": [4.0, 4.0]}), "newer": rounds({"v": [3.0, 3.0]})}
        text = ab.report_text(runs)
        self.assertEqual([line.split()[3] for line in text.splitlines() if line.startswith("v ")], ["-1.00", "-2.00"])

    def test_one_round_or_one_program_says_little(self):
        text = ab.report_text({"old": rounds({"v": [5.0]}), "new": rounds({"v": [4.0]})})
        self.assertIn("One round says nothing", text)
        self.assertEqual(line_of(text, "v ").split(), ["v", "5.00", "4.00", "-1.00", "?"])
        self.assertIn("give two programs at least", ab.report_text({"old": rounds({"v": [5.0, 5.2]})}))

    def test_what_not_every_program_has_is_left_out_and_named(self):
        runs = {"old": rounds({"v": [5.0, 5.0, 5.0], "only old": [1.0, 1.0, 1.0]}), "new": rounds({"v": [4.0, 4.0]})}
        del runs["old"][2]["only old"]
        text = ab.report_text(runs)
        self.assertIn("2 rounds (1 2)", text)
        self.assertIn("rounds not in every program and left out: 3", text)
        self.assertIn("not in every round of every program and left out: only old", text)
        self.assertEqual([line.split()[0] for line in text.splitlines() if "-1.00" in line][:2], ["v", "all"])
        nothing = ab.report_text({"old": rounds({"a": [5.0]}), "new": rounds({"b": [4.0]})})
        self.assertIn("left out: a, b", nothing)
        self.assertIn("no view or flight was measured by every program", nothing)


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

    def two_programs(self):
        return ["--variant", "old=" + self.program(5), "--variant", "new=" + self.program(4)]

    def test_run_takes_turns_and_keeps_everything_in_the_folder(self):
        out = self.dir / "out"
        code, printed = self.run_ab("run", out, *self.two_programs(), "--views", self.dir / "list.views", "--flights",
                                    self.dir / "flights.txt", "--rounds", 2, "--", "--journal", self.journal)
        self.assertEqual(code, 0, printed)
        journal = self.journal.read_text()
        started = [("5" if "--cost 5" in line else "4") + (" views" if "--views" in line else " climb")
                   for line in journal.splitlines()]
        self.assertEqual(started, ["5 views", "4 views", "5 climb", "4 climb",
                                   "4 views", "5 views", "4 climb", "5 climb"])
        # Whole paths, and the folder's own copy of the list: a launcher may start viper from elsewhere.
        self.assertIn(f"--views {out.resolve()}/list.views --views-out {out.resolve()}/old/1 --log-dir", journal)
        self.assertIn(f"--air 1,2,3,4,5 --seconds 20 --log-dir {out.resolve()}/new/2/climb", journal)
        self.assertTrue((out / "new" / "2" / "rows.jsonl").exists())
        self.assertTrue((out / "old" / "1" / "climb" / "viper-1.log").exists())
        manifest = json.loads((out / "ab.json").read_text())
        self.assertEqual(list(manifest["variants"]), ["old", "new"])
        self.assertEqual((manifest["rounds"], manifest["complete"], manifest["views"]), (2, 2, "list.views"))
        self.assertEqual((out / "list.views").read_text(), (self.dir / "list.views").read_text())
        report = (out / "report.txt").read_text()
        self.assertIn(report, printed)
        for line in ("low                   5.00       4.00     -1.00    0.00  faster",
                     "climb                 5.00       4.00     -1.00    0.00  faster",
                     "3 faster, 0 slower, 0 unclear of 3"):
            self.assertIn(line, report)
        self.assertEqual(self.run_ab("report", out), (0, report))

    def test_the_launcher_goes_in_front(self):
        launcher = self.dir / "launcher.py"
        launcher.write_text("import subprocess, sys\nopen(sys.argv[1], 'a').write('launched\\n')\n"
                            "sys.exit(subprocess.run(sys.argv[2:]).returncode)\n")
        code, printed = self.run_ab("run", self.dir / "out", *self.two_programs(), "--views", self.dir / "list.views",
                                    "--rounds", 1, "--launcher",
                                    shlex.join([sys.executable, str(launcher), str(self.dir / "launched.txt")]),
                                    "--", "--journal", self.journal)
        self.assertEqual(code, 0, printed)
        self.assertEqual((self.dir / "launched.txt").read_text(), "launched\nlaunched\n")

    def test_a_round_that_was_not_finished_is_not_read(self):
        out = self.dir / "out"
        code, printed = self.run_ab("run", out, *self.two_programs(), "--views", self.dir / "list.views", "--rounds", 3,
                                    "--", "--journal", self.journal, "--fail", "old/2")
        self.assertEqual(code, 1)
        self.assertIn("exit 7: stopped here. The 1 rounds that are complete", printed)
        self.assertEqual(len(self.journal.read_text().splitlines()), 4)  # round 2 begins with `new`, then `old` fails
        self.assertFalse((out / "report.txt").exists())
        # Both programs have left rows of round 2, `old` of its first view only.
        self.assertEqual(len((out / "old" / "2" / "rows.jsonl").read_text().splitlines()), 1)
        code, printed = self.run_ab("report", out)
        self.assertEqual(code, 0)
        self.assertIn("1 round (1)", printed)
        self.assertEqual(line_of(printed, "high").split()[:4], ["high", "5.00", "4.00", "-1.00"])

    def test_results_are_never_written_over(self):
        out = self.dir / "out"
        out.mkdir()
        (out / "something").write_text("kept")
        for there in (out, out / "something"):
            code, printed = self.run_ab("run", there, *self.two_programs(), "--views", self.dir / "list.views")
            self.assertEqual(code, 2)
            self.assertIn("is there already", printed)
        self.assertFalse(self.journal.exists())

    def test_what_run_needs(self):
        views = ["--views", self.dir / "list.views"]
        (self.dir / "clash.txt").write_text("low --air 1,2,3,4,5\n")
        for arguments, said in ((self.two_programs(), "nothing to run"),
                                (["--variant", "no command", *views], "NAME=COMMAND"),
                                (["--variant", "a/b=x", "--variant", "c=x", *views], "NAME=COMMAND"),
                                (["--variant", "old=x", *views], "two programs at least"),
                                (["--variant", "old=x", "--variant", "old=y", *views], "two programs at least"),
                                ([*self.two_programs(), "--views", self.dir / "none.views"], "no such list"),
                                ([*self.two_programs(), *views, "--flights", self.dir / "clash.txt"],
                                 "named twice among the views and flights: low")):
            code, printed = self.run_ab("run", self.dir / "new", *arguments)
            self.assertEqual(code, 2, printed)
            self.assertIn(said, printed)
        self.assertFalse((self.dir / "new").exists())
        code, printed = self.run_ab("run", self.dir / "new", "--variant", f"old={self.dir}/no-such-program",
                                    "--variant", "new=" + self.program(4), *views)
        self.assertEqual(code, 1)
        self.assertIn("no-such-program (No such file or directory): stopped here", printed)

    def rows_folder(self, name, cost):
        (self.dir / name).mkdir()
        (self.dir / name / "rows.jsonl").write_text(json.dumps(
            {"camera": {"name": "v"}, "total": {"median_ms": cost, "p99_ms": cost}, "passes": []}) + "\n")

    def test_runs_made_some_other_way_by_the_number_in_their_names(self):
        for name, cost in (("nt-old-2", 5.0), ("nt-old-10", 5.2), ("nt-new-2", 4.0), ("nt-new-10", 4.2),
                           ("nt-new-11", 9.0)):
            self.rows_folder(name, cost)
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/nt-old-*", "--runs",
                                    f"new={self.dir}/nt-new-*")
        self.assertEqual(code, 0, printed)
        self.assertIn("old: rounds 2 10 (the last number of each path)", printed)
        self.assertIn("new: rounds 2 10 11 (the last number of each path)", printed)
        self.assertIn("2 rounds (2 10)", printed)
        self.assertIn("rounds not in every program and left out: 11", printed)
        self.assertEqual(line_of(printed, "v ").split(), ["v", "5.10", "4.10", "-1.00", "0.00", "faster"])

    def test_runs_made_some_other_way_in_their_order(self):
        # `b4` ends in a number and `base` does not: decided once for all, or these would be rounds 1 and 4.
        for name, cost in (("base", 5.0), ("b4", 4.0)):
            self.rows_folder(name, cost)
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/base", "--runs", f"new={self.dir}/b4")
        self.assertIn("new: rounds 1 (the paths in their order)", printed)
        self.assertEqual(line_of(printed, "v ").split()[:4], ["v", "5.00", "4.00", "-1.00"])

    def test_logs_named_by_their_time_of_day_are_rounds_in_their_order(self):
        for name, cost in (("viper-20261230-032238.log", 5.0), ("viper-20261230-032322.log", 5.0),
                           ("viper-20261230-032300.log", 4.5), ("viper-20261230-032343.log", 4.5)):
            (self.dir / name).write_text("".join(
                'spike: {"frame":%d,"span_ms":%.1f,"passes":[]}\n' % (i, cost) for i in range(2 * START_FRAMES)))
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/*03223*", "--runs", f"old={self.dir}/*032322*",
                                    "--runs", f"new={self.dir}/*032300*", "--runs", f"new={self.dir}/*032343*")
        self.assertIn("old: rounds 1 2 (the paths in their order)", printed)
        self.assertEqual(line_of(printed, "flight").split()[:4], ["flight", "5.00", "4.50", "-0.50"])

    def test_a_single_log_is_one_flight(self):
        for name, cost in (("old.0", 5.0), ("old.1", 5.0), ("new.0", 4.5), ("new.1", 4.5)):
            (self.dir / name).write_text("".join(
                'spike: {"frame":%d,"span_ms":%.1f,"passes":[]}\n' % (i, 99.0 if i < START_FRAMES else cost)
                for i in range(2 * START_FRAMES)))
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/old.*", "--runs", f"new={self.dir}/new.*")
        self.assertEqual(line_of(printed, "flight").split(), ["flight", "5.00", "4.50", "-0.50", "0.00", "faster"])

    def test_what_report_needs(self):
        self.assertEqual(self.run_ab("report")[0], 2)
        code, printed = self.run_ab("report", self.dir)
        self.assertEqual(code, 2)
        self.assertIn("was not made by `run`", printed)
        code, printed = self.run_ab("report", "--runs", f"old={self.dir}/none-*", "--runs", f"new={self.dir}/no-*")
        self.assertIn("old: nothing found", printed)
        self.assertIn("no view or flight was measured by every program", printed)


if __name__ == "__main__":
    unittest.main()
