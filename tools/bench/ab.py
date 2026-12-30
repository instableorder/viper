#!/usr/bin/env python3
"""A against B: what a change to the renderer costs or saves, and how sure that is.

    ab.py run OUT --variant NAME=COMMAND --variant NAME=COMMAND [--variant ...]
          [--views FILE] [--flights FILE] [--rounds N] [--launcher COMMAND]
          [-- OPTIONS FOR EVERY RUN]
    ab.py report [OUT] [--runs NAME=PATHS ...] [--base NAME] [--passes NAMES]
          [--stat median|p99] [--unsteady PERCENT]

`run` starts the programs in turn, round after round, and ends with the report. A
COMMAND is a program and whatever options only it gets. `--views` is a list for `viper
--views`; a line of `--flights` is a name and the options of that flight (`--air ...
--seconds 20`), flown with one line of GPU times per frame in its log. `--launcher` goes
in front of every command: the wrapper that keeps a run off the card while the owner
flies. OUT must be new: OUT/NAME/ROUND holds a round's rows.jsonl and pictures, and a
folder with the log of each flight. Only rounds that every program has finished are
read, so a run that was stopped can still be reported.

`report` reads such a folder, or runs made some other way: `--runs NAME=PATHS` names the
rounds of one program, each a folder with a rows.jsonl or the log of a single flight. A
`*` in PATHS is expanded here. If every path has a last number of its own and the
programs share some of them, those are the rounds; else the paths in their order are.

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
UNSTEADY_PERCENT = 15.0
MOVED_MS = 0.02  # a pass that changed by less is not listed
# Student's t for 19 out of 20, by rounds - 2.
T95 = (12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179,
       2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064,
       2.060, 2.056, 2.052, 2.048, 2.045, 2.042)

Round = dict[str, Measured]  # by view or flight
Rounds = dict[int, Round]  # by round


def named_lines(path: Path) -> list[tuple[str, list[str]]]:
    """The lines of a list of views or flights: a name, and options."""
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


def refused(args: argparse.Namespace) -> str:
    """Why this cannot be run, or nothing."""
    if args.out.exists() and (not args.out.is_dir() or any(args.out.iterdir())):
        return f"{args.out} is there already: results are never written over"
    names = [v.split("=", 1)[0] for v in args.variant if "=" in v]
    if len(names) != len(args.variant) or not all(re.fullmatch(r"[\w.+-]+", n) for n in names):
        return "each --variant is NAME=COMMAND, with a name that can be a folder's"
    if len(set(names)) < 2 or len(set(names)) != len(names):
        return ("give two programs at least, each with a name of its own (the same program twice shows how far "
                "its runs agree)")
    if not args.views and not args.flights:
        return "nothing to run: give --views, --flights or both"
    missing = [str(listed) for listed in (args.views, args.flights) if listed and not listed.is_file()]
    if missing:
        return f"no such list: {', '.join(missing)}"
    measured = [name for listed in (args.views, args.flights) if listed for name, _ in named_lines(listed)]
    twice = sorted({name for name in measured if measured.count(name) > 1})
    return f"named twice among the views and flights: {', '.join(twice)}" if twice else ""


def run(args: argparse.Namespace) -> int:
    why_not = refused(args)
    if why_not:
        print(why_not, file=sys.stderr)
        return 2
    # A launcher may start the program from another folder.
    out = args.out.resolve()
    variants = dict(v.split("=", 1) for v in args.variant)
    flights = named_lines(args.flights) if args.flights else []
    out.mkdir(parents=True, exist_ok=True)
    for listed in (args.views, args.flights):
        if listed:
            shutil.copy(listed, out / listed.name)
    manifest = {"started": datetime.datetime.now().isoformat(timespec="seconds"), "rounds": args.rounds,
                "complete": 0, "variants": variants, "every_run": args.every_run, "launcher": args.launcher,
                "views": args.views.name if args.views else None,
                "flights": args.flights.name if args.flights else None}

    def note() -> None:
        (out / MANIFEST).write_text(json.dumps(manifest, indent=1) + "\n")

    def start(name: str, where: Path, options: list[str]) -> bool:
        where.mkdir(parents=True, exist_ok=True)
        command = (shlex.split(args.launcher) + shlex.split(variants[name]) + args.every_run +
                   options + ["--log-dir", str(where)])
        print(f"{where.relative_to(out)}: {shlex.join(command)}", flush=True)
        try:
            ended = f"exit {subprocess.run(command, check=False).returncode}"
        except OSError as error:
            ended = f"cannot start {command[0]} ({error.strerror})"
        except KeyboardInterrupt:
            ended = "interrupted"
        if ended != "exit 0":
            print(f"{ended}: stopped here. The {manifest['complete']} rounds that are complete can be read "
                  f"with `report {args.out}`", file=sys.stderr)
        return ended == "exit 0"

    note()
    for r in range(args.rounds):
        order = turns(list(variants), r)
        if args.views:
            for name in order:
                where = out / name / str(r + 1)
                if not start(name, where, ["--views", str(out / args.views.name), "--views-out", str(where)]):
                    return 1
        for flight, options in flights:
            for name in order:
                if not start(name, out / name / str(r + 1) / flight, ["--spike-ms", EVERY_FRAME_MS] + options):
                    return 1
        manifest["complete"] = r + 1
        note()
    text = report_text(read_folder(out))
    (out / REPORT).write_text(text)
    print(text, end="")
    return 0


def read_round(path: Path) -> Round:
    """A folder of one round, or the log of one flight."""
    if path.is_file():
        frames = viper_log.read_frames(path)
        return {"flight": viper_log.measured_frames(frames)} if frames else {}
    found: Round = {}
    rows = path / "rows.jsonl"
    if rows.exists():
        for row in viper_log.read_rows(rows):
            found[row["camera"]["name"]] = viper_log.measured_row(row)
    for flight in sorted(p for p in path.iterdir() if p.is_dir()):
        logs = sorted(flight.glob("*.log"))  # named by their start: the last one is the run that counts
        frames = viper_log.read_frames(logs[-1]) if logs else []
        if frames:
            found[flight.name] = viper_log.measured_frames(frames)
    return found


def read_folder(out: Path) -> dict[str, Rounds]:
    """The rounds that `run` finished for every program: one that was stopped has left half a round behind."""
    manifest = json.loads((out / MANIFEST).read_text())
    return {name: {r: read_round(out / name / str(r)) for r in range(1, manifest["complete"] + 1)}
            for name in manifest["variants"]}


def read_paths(named: list[str]) -> tuple[dict[str, Rounds], list[str]]:
    """The runs, and for each program which rounds were found."""
    paths: dict[str, list[Path]] = {}
    for item in named:
        name, pattern = item.split("=", 1)
        paths.setdefault(name, []).extend(Path(p) for p in sorted(glob.glob(pattern)))
    last_numbers = {name: [re.findall(r"\d+", p.name)[-1:] for p in found] for name, found in paths.items()}
    own = {name: {int(n[0]) for n in numbers if n} for name, numbers in last_numbers.items()}
    # Logs are named by their time of day: such numbers are no rounds, and no two programs share one.
    numbered = (all(len(own[name]) == len(found) for name, found in paths.items())
                and bool(set.intersection(*own.values())))
    runs: dict[str, Rounds] = {}
    found_rounds = []
    for name, found in paths.items():
        rounds = [int(last_numbers[name][i][0]) if numbered else i + 1 for i in range(len(found))]
        runs[name] = {r: read_round(p) for r, p in zip(rounds, found)}
        found_rounds.append(f"{name}: rounds {' '.join(map(str, sorted(rounds)))}"
                            + (" (the last number of each path)" if numbered else " (the paths in their order)")
                            if found else f"{name}: nothing found")
    return runs, found_rounds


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

    def __init__(self, runs: dict[str, Rounds], base: str, passes: list[str], stat: str, unsteady_percent: float):
        self.runs = runs
        self.base = base
        self.passes = passes
        self.stat = stat
        every = [set(rounds) for rounds in runs.values()]
        self.rounds = sorted(set.intersection(*every))
        self.rounds_left_out = sorted(set.union(*every) - set(self.rounds))
        measured = [set(rounds[r]) for rounds in runs.values() for r in self.rounds]
        in_all = set.intersection(*measured) if measured else set()
        first = runs[base][self.rounds[0]] if self.rounds else {}
        self.subjects = [s for s in first if s in in_all]
        self.subjects_left_out = sorted(set.union(*measured) - in_all) if measured else []
        self.apart_percent = {s: self.rounds_apart_percent(s) for s in self.subjects}
        self.steady = [s for s in self.subjects if self.apart_percent[s] <= unsteady_percent]
        self.width = max(len(s) for s in self.subjects + ["all steady ones"])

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

    def header(self) -> list[str]:
        what = ("passes " + ", ".join(self.passes) if self.passes
                else "whole frame" if self.stat == "median" else "slowest hundredth of the frames")
        lines = [f"{what}, ms; {len(self.rounds)} round{'s' if len(self.rounds) != 1 else ''} "
                 f"({' '.join(map(str, self.rounds))})"]
        if self.rounds_left_out:
            lines.append(f"rounds not in every program and left out: {' '.join(map(str, self.rounds_left_out))}")
        if self.subjects_left_out:
            lines.append(f"not in every round of every program and left out: {', '.join(self.subjects_left_out)}")
        if len(self.rounds) == 1:
            lines.append("One round says nothing about how sure a difference is: run three at least.")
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
            else:
                line += f"  unsteady: rounds {self.apart_percent[s]:.0f} % apart, not counted"
            lines.append(line)
        if not self.steady:
            return lines
        apart = self.steady_means(lambda s, i: self.ms(name, s)[i] - self.ms(self.base, s)[i])
        lines.append(f"{'all steady ones':{self.width}}  {'':9}  {'':9}  {statistics.mean(apart):+8.2f}  "
                     f"{plus_minus(half_range(apart))}  {verdicts['faster']} faster, {verdicts['slower']} slower, "
                     f"{verdicts['unclear']} unclear of {len(self.steady)}")
        return lines + self.by_pass(name)

    def steady_means(self, of: Callable[[str, int], float]) -> list[float]:
        """Of each round, the mean over the steady views of `of(view, index of the round)`: the round is what
        is repeated, the views of one run are not independent."""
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


def report_text(runs: dict[str, Rounds], base: str = "", passes: str = "", stat: str = "median",
                unsteady_percent: float = UNSTEADY_PERCENT) -> str:
    if len(runs) < 2:
        return "give two programs at least (the same program twice shows how far its runs agree)\n"
    if base and base not in runs:
        return f"no program is called {base}: there are {', '.join(runs)}\n"
    compared = Comparison(runs, base or next(iter(runs)), [n.strip() for n in passes.split(",")] if passes else [],
                          stat, unsteady_percent)
    lines = compared.header()
    if not compared.subjects:
        return "\n".join(lines + ["no view or flight was measured by every program in a common round"]) + "\n"
    for name in runs:
        if name != compared.base:
            lines += compared.against_base(name)
    return "\n".join(lines) + "\n"


def report(args: argparse.Namespace) -> int:
    if bool(args.out) == bool(args.runs):
        print("give a folder made by `run`, or --runs", file=sys.stderr)
        return 2
    if args.out and not (args.out / MANIFEST).exists():
        print(f"{args.out} was not made by `run` (it has no {MANIFEST}): name its rounds with --runs", file=sys.stderr)
        return 2
    if args.out:
        runs = read_folder(args.out)
    else:
        runs, found_rounds = read_paths(args.runs)
        print("\n".join(found_rounds))
    print(report_text(runs, args.base or "", args.passes or "", args.stat, args.unsteady), end="")
    return 0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)

    r = commands.add_parser("run", help="start the programs in turn, then report")
    r.add_argument("out", type=Path)
    r.add_argument("--variant", action="append", required=True, metavar="NAME=COMMAND")
    r.add_argument("--views", type=Path)
    r.add_argument("--flights", type=Path)
    r.add_argument("--rounds", type=int, default=3)
    r.add_argument("--launcher", default="", metavar="COMMAND")
    r.set_defaults(action=run)

    p = commands.add_parser("report", help="read what was measured")
    p.add_argument("out", type=Path, nargs="?")
    p.add_argument("--runs", action="append", metavar="NAME=PATHS")
    p.add_argument("--base", help="the program the others are compared with (default: the first)")
    p.add_argument("--passes", help="these passes instead of the whole frame, with commas between")
    p.add_argument("--stat", choices=("median", "p99"), default="median")
    p.add_argument("--unsteady", type=float, default=UNSTEADY_PERCENT,
                   help=f"percent of its frame time a view's rounds may differ by (default {UNSTEADY_PERCENT:g})")
    p.set_defaults(action=report)

    own, every_run = (argv[:argv.index("--")], argv[argv.index("--") + 1:]) if "--" in argv else (argv, [])
    args = parser.parse_args(own)
    args.every_run = every_run
    return args.action(args)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
