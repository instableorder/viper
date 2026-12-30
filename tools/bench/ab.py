#!/usr/bin/env python3
"""A against B: what a change to the renderer costs or saves, and how sure that is.

    ab.py run OUT --variant NAME=COMMAND [--variant NAME=COMMAND ...]
          [--views FILE] [--flights FILE] [--rounds N] [--launcher COMMAND]
          [-- OPTIONS FOR EVERY RUN]
    ab.py report [OUT] [--runs NAME=PATHS ...] [--base NAME] [--passes NAMES]
          [--stat median|p99] [--skip-frames N] [--unsteady PERCENT]

`run` starts the programs in turn, round after round, and ends with the report. A
COMMAND is a program and whatever options only it gets. `--views` is a list for `viper
--views`; a line of `--flights` is a name and the options of that flight (`--air ...
--seconds 20`), flown with one line of GPU times per frame in its log. `--launcher` goes
in front of every command: the wrapper that keeps a run off the card while the owner
flies. OUT must be new: OUT/NAME/ROUND holds a round's rows.jsonl and pictures, and a
folder with the log of each flight.

`report` reads such a folder, or runs made some other way: `--runs NAME=PATHS` names the
rounds of one program, each a folder as above or the log of a single flight. A path's
last number is its round; a `*` in PATHS is expanded here.

For each view and flight it prints the mean over the rounds, the difference to the
first program (or `--base`) and the range in which the true difference lies 19 times out
of 20, from how much the rounds disagree. A view whose rounds differ by more than
`--unsteady` percent of its frame time in any program is marked and left out of the
sums: something else was on the card. Times are the median of the whole frame, or with
`--stat p99` its slowest hundredth, or with `--passes` the median of those passes
(`'clouds*'`: all whose names begin so).
"""
from __future__ import annotations

import argparse
import datetime
import glob
import json
import math
import re
import shlex
import shutil
import statistics
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import viper_log  # noqa: E402
from viper_log import Measured  # noqa: E402

MANIFEST = "ab.json"
REPORT = "report.txt"
EVERY_FRAME_MS = "0.01"  # `--spike-ms`: a line for every frame
MOVED_MS = 0.02  # a pass that changed by less is not listed
# Student's t for 19 out of 20, by rounds - 2.
T95 = (12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179,
       2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064,
       2.060, 2.056, 2.052, 2.048, 2.045, 2.042)

Round = dict[str, Measured]  # by view or flight
Rounds = dict[int, Round]  # by round


# ---- run ------------------------------------------------------------------------------


def named_lines(path: Path) -> list[tuple[str, list[str]]]:
    """The lines of a list of flights: a name, and options."""
    found = []
    for line in path.read_text().splitlines():
        words = shlex.split(line, comments=True)
        if words:
            found.append((words[0], words[1:]))
    return found


def turns(names: list[str], round_index: int) -> list[str]:
    """Each round begins with another program, so none always runs on a warmer card."""
    start = round_index % len(names)
    return names[start:] + names[:start]


def run(args: argparse.Namespace) -> int:
    out: Path = args.out
    if out.exists() and any(out.iterdir()):
        print(f"{out} is not empty: results are never written over", file=sys.stderr)
        return 2
    if not args.views and not args.flights:
        print("nothing to run: give --views, --flights or both", file=sys.stderr)
        return 2
    variants = dict(v.split("=", 1) for v in args.variant if "=" in v)
    if len(variants) != len(args.variant) or not all(re.fullmatch(r"[\w.+-]+", n) for n in variants):
        print("each --variant is NAME=COMMAND, with a name of its own that can be a folder's", file=sys.stderr)
        return 2
    flights = named_lines(args.flights) if args.flights else []
    out.mkdir(parents=True, exist_ok=True)
    for listed in (args.views, args.flights):
        if listed:
            shutil.copy(listed, out / listed.name)
    manifest = {"schema": 1, "started": datetime.datetime.now().isoformat(timespec="seconds"),
                "rounds": args.rounds, "variants": variants, "every_run": args.every_run,
                "launcher": args.launcher,
                "views": args.views.name if args.views else None,
                "flights": args.flights.name if args.flights else None}
    (out / MANIFEST).write_text(json.dumps(manifest, indent=1) + "\n")

    def start(name: str, where: Path, options: list[str]) -> bool:
        where.mkdir(parents=True, exist_ok=True)
        command = (shlex.split(args.launcher) + shlex.split(variants[name]) + args.every_run +
                   options + ["--log-dir", str(where)])
        print(f"{where.relative_to(out)}: {shlex.join(command)}", flush=True)
        try:
            failed = f"exit {subprocess.run(command, check=False).returncode}"
        except OSError as error:
            failed = f"cannot start {command[0]} ({error.strerror})"
        if failed != "exit 0":
            print(f"{failed}: stopped here. Rounds that are complete can still be read "
                  f"with `report {out}`", file=sys.stderr)
        return failed == "exit 0"

    for r in range(args.rounds):
        order = turns(list(variants), r)
        if args.views:
            for name in order:
                where = out / name / str(r + 1)
                if not start(name, where, ["--views", str(args.views), "--views-out", str(where)]):
                    return 1
        for flight, options in flights:
            for name in order:
                where = out / name / str(r + 1) / flight
                if not start(name, where, ["--spike-ms", EVERY_FRAME_MS] + options):
                    return 1
    text = report_text(read_folder(out, args.skip_frames), args)
    (out / REPORT).write_text(text)
    print(text, end="")
    return 0


# ---- what was measured ----------------------------------------------------------------


def read_round(path: Path, skip_frames: int) -> Round:
    """A folder of one round, or the log of one flight."""
    if path.is_file():
        frames = viper_log.read_frames(path, skip_frames)
        return {"flight": viper_log.measured_frames(frames)} if frames else {}
    found: Round = {}
    rows = path / "rows.jsonl"
    if rows.exists():
        for row in viper_log.read_rows(rows):
            found[row["camera"]["name"]] = viper_log.measured_row(row)
    for flight in sorted(p for p in path.iterdir() if p.is_dir()):
        logs = sorted(flight.glob("*.log"))  # named by their start: the last one is the run that counts
        frames = viper_log.read_frames(logs[-1], skip_frames) if logs else []
        if frames:
            found[flight.name] = viper_log.measured_frames(frames)
    return found


def read_rounds(paths: dict[int, Path], skip_frames: int) -> Rounds:
    """Only rounds in which something was measured: a run that failed leaves an empty folder."""
    measured = {r: read_round(path, skip_frames) for r, path in paths.items()}
    return {r: found for r, found in measured.items() if found}


def read_folder(out: Path, skip_frames: int) -> dict[str, Rounds]:
    manifest = out / MANIFEST
    names = (list(json.loads(manifest.read_text())["variants"]) if manifest.exists()
             else sorted(p.name for p in out.iterdir() if p.is_dir()))
    runs: dict[str, Rounds] = {}
    for name in names:
        folder = out / name
        rounds = [p for p in folder.iterdir() if p.is_dir() and p.name.isdigit()] if folder.is_dir() else []
        runs[name] = read_rounds({int(p.name): p for p in rounds}, skip_frames)
    return runs


def read_paths(named: list[str], skip_frames: int) -> dict[str, Rounds]:
    paths: dict[str, list[Path]] = {}
    for item in named:
        name, pattern = item.split("=", 1)
        paths.setdefault(name, []).extend(Path(p) for p in sorted(glob.glob(pattern)))
    runs: dict[str, Rounds] = {}
    for name, found in paths.items():
        numbers = [re.findall(r"\d+", p.name) for p in found]
        numbered = all(numbers) and len({n[-1] for n in numbers}) == len(found)
        runs[name] = read_rounds({int(numbers[i][-1]) if numbered else i + 1: p for i, p in enumerate(found)},
                                 skip_frames)
    return runs


# ---- the report -----------------------------------------------------------------------


def half_range(values: list[float]) -> float | None:
    """Half the range in which the mean lies 19 times out of 20. None: a single round
    says nothing about that."""
    n = len(values)
    if n < 2:
        return None
    t = T95[n - 2] if n - 2 < len(T95) else 1.96
    return t * statistics.stdev(values) / math.sqrt(n)


def wanted(passes: dict[str, float], names: list[str]) -> float:
    return sum(ms for name, ms in passes.items()
               if any(name == n or (n.endswith("*") and name.startswith(n[:-1])) for n in names))


def judged(mean: float, half: float | None) -> str:
    if half is None or abs(mean) <= half:
        return "unclear"
    return "faster" if mean < 0 else "slower"


def plus_minus(half: float | None) -> str:
    return "     ?" if half is None else f"{half:6.2f}"


class Comparison:
    """The programs' runs, as far as every program has them."""

    def __init__(self, runs: dict[str, Rounds], args: argparse.Namespace):
        self.runs = runs
        self.stat: str = args.stat
        self.passes = [n.strip() for n in args.passes.split(",")] if args.passes else []
        self.base: str = args.base or next(iter(runs))
        every = [set(rounds) for rounds in runs.values()]
        self.rounds = sorted(set.intersection(*every))
        self.left_out = sorted(set.union(*every) - set(self.rounds))
        first = runs[self.base][self.rounds[0]] if self.rounds and self.base in runs else {}
        self.subjects = [s for s in first if all(s in rounds[r] for rounds in runs.values() for r in self.rounds)]
        self.apart_percent = {s: self.rounds_apart_percent(s) for s in self.subjects}
        self.steady = [s for s in self.subjects if self.apart_percent[s] <= args.unsteady]
        self.width = max((len(s) for s in self.subjects + ["all steady ones"]))

    def rounds_apart_percent(self, subject: str) -> float:
        """How far the rounds of the program that agrees least with itself are apart, of the frame time."""
        worst = 0.0
        for rounds in self.runs.values():
            frames = [rounds[r][subject].frame["median"] for r in self.rounds]
            worst = max(worst, 100.0 * (max(frames) - min(frames)) / max(min(frames), 1e-9))
        return worst

    def ms(self, name: str, subject: str) -> list[float]:
        """Of each round."""
        measured = [self.runs[name][r][subject] for r in self.rounds]
        return [wanted(m.passes, self.passes) if self.passes else m.frame[self.stat] for m in measured]

    def marked(self, subject: str) -> str:
        apart = self.apart_percent[subject]
        return "" if subject in self.steady else f"  unsteady: rounds {apart:.0f} % apart, not counted"

    def header(self) -> list[str]:
        what = ("passes " + ", ".join(self.passes) if self.passes
                else "whole frame" if self.stat == "median" else "slowest hundredth of the frames")
        lines = [f"{what}, ms; {len(self.rounds)} round{'s' if len(self.rounds) != 1 else ''} "
                 f"({' '.join(map(str, self.rounds))})"]
        if self.left_out:
            lines[0] += f"; not in every program and left out: {' '.join(map(str, self.left_out))}"
        if len(self.rounds) < 2:
            lines.append("One round says nothing about how sure a difference is: run three at least.")
        return lines

    def alone(self) -> list[str]:
        """One program: how far its own rounds are apart."""
        lines = ["", f"{'':{self.width}}  {self.base:>9}  {'apart':>9}"]
        for s in self.subjects:
            ms = self.ms(self.base, s)
            lines.append(f"{s:{self.width}}  {statistics.mean(ms):9.2f}  {max(ms) - min(ms):9.2f}{self.marked(s)}")
        return lines

    def against_base(self, name: str) -> list[str]:
        lines = ["", f"{'':{self.width}}  {self.base:>9}  {name:>9}  {'differs':>8}  {'+-':>6}"]
        verdicts = {"faster": 0, "slower": 0, "unclear": 0}
        for s in self.subjects:
            before, after = self.ms(self.base, s), self.ms(name, s)
            apart = [b - a for a, b in zip(before, after)]
            half = half_range(apart)
            line = (f"{s:{self.width}}  {statistics.mean(before):9.2f}  {statistics.mean(after):9.2f}  "
                    f"{statistics.mean(apart):+8.2f}  {plus_minus(half)}")
            if s in self.steady:
                verdict = judged(statistics.mean(apart), half)
                verdicts[verdict] += 1
                line += "" if verdict == "unclear" else f"  {verdict}"
            lines.append(line + self.marked(s))
        if not self.steady:
            return lines
        apart = self.steady_means(lambda s, i: self.ms(name, s)[i] - self.ms(self.base, s)[i])
        lines.append(f"{'all steady ones':{self.width}}  {'':9}  {'':9}  {statistics.mean(apart):+8.2f}  "
                     f"{plus_minus(half_range(apart))}  {verdicts['faster']} faster, {verdicts['slower']} slower, "
                     f"{verdicts['unclear']} unclear of {len(self.steady)}")
        return lines + self.by_pass(name)

    def steady_means(self, of: Callable[[str, int], float]) -> list[float]:
        """Of each round, the mean over the steady views of `of(view, index of the round)`."""
        return [statistics.mean(of(s, i) for s in self.steady) for i in range(len(self.rounds))]

    def by_pass(self, name: str) -> list[str]:
        def passes(program: str, subject: str, i: int) -> dict[str, float]:
            return self.runs[program][self.rounds[i]][subject].passes

        every = {p for program in (self.base, name) for s in self.steady for i in range(len(self.rounds))
                 for p in passes(program, s, i)}
        moved = []
        for p in every:
            apart = self.steady_means(
                lambda s, i: passes(name, s, i).get(p, 0.0) - passes(self.base, s, i).get(p, 0.0))
            if abs(statistics.mean(apart)) >= MOVED_MS:
                moved.append((statistics.mean(apart), p, half_range(apart)))
        if not moved:
            return []
        width = max(len(p) for _, p, _ in moved)
        return [f"by pass, median ms, mean of the steady ones (those that moved by {MOVED_MS} or more):"] + \
               [f"  {p:{width}}  {mean:+8.2f}  {plus_minus(half)}" for mean, p, half in sorted(moved)]


def report_text(runs: dict[str, Rounds], args: argparse.Namespace) -> str:
    if args.base and args.base not in runs:
        return f"no program is called {args.base}: there are {', '.join(runs)}\n"
    compared = Comparison(runs, args)
    if not compared.subjects:
        return "no view or flight was measured by every program in a common round\n"
    lines = compared.header()
    others = [name for name in runs if name != compared.base]
    for name in others:
        lines += compared.against_base(name)
    if not others:
        lines += compared.alone()
    return "\n".join(lines) + "\n"


def report(args: argparse.Namespace) -> int:
    if bool(args.out) == bool(args.runs):
        print("give a folder made by `run`, or --runs", file=sys.stderr)
        return 2
    runs = read_folder(args.out, args.skip_frames) if args.out else read_paths(args.runs, args.skip_frames)
    empty = [name for name, rounds in runs.items() if not rounds]
    if empty or not runs:
        print(f"nothing measured was found for {', '.join(empty) or 'any program'}", file=sys.stderr)
        return 2
    print(report_text(runs, args), end="")
    return 0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)

    def reading(p: argparse.ArgumentParser) -> None:
        p.add_argument("--base", help="the program the others are compared with (default: the first)")
        p.add_argument("--passes", help="these passes instead of the whole frame, with commas between")
        p.add_argument("--stat", choices=("median", "p99"), default="median")
        p.add_argument("--skip-frames", type=int, default=300,
                       help="frames at the start of a flight that do not count (default 300)")
        p.add_argument("--unsteady", type=float, default=15.0,
                       help="percent of its frame time a view's rounds may differ by (default 15)")

    r = commands.add_parser("run", help="start the programs in turn, then report")
    r.add_argument("out", type=Path)
    r.add_argument("--variant", action="append", required=True, metavar="NAME=COMMAND")
    r.add_argument("--views", type=Path)
    r.add_argument("--flights", type=Path)
    r.add_argument("--rounds", type=int, default=3)
    r.add_argument("--launcher", default="", metavar="COMMAND")
    reading(r)
    r.set_defaults(action=run)

    p = commands.add_parser("report", help="read what was measured")
    p.add_argument("out", type=Path, nargs="?")
    p.add_argument("--runs", action="append", metavar="NAME=PATHS")
    reading(p)
    p.set_defaults(action=report)

    own, every_run = (argv[:argv.index("--")], argv[argv.index("--") + 1:]) if "--" in argv else (argv, [])
    args = parser.parse_args(own)
    args.every_run = every_run
    return args.action(args)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
