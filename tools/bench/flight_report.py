#!/usr/bin/env python3
"""What a flight cost: the GPU times and the frame rate out of a log of `viper`.

    flight_report.py LOG [LOG ...] [--list FILE] [--hz HZ] [--after SECONDS]

For each log: where the GPU time went, the heaviest moment, how often the headset's rate
was held and at which GPU times it was not, each drop to a lower rate that the log
notes, and the flight minute by minute. A log has a look at the GPU every 5 s (each
pass's smoothed time just then), not every frame, and the frames a second over the same
5 s: this reads those. In a headset only the time counts in which the pilot wore it
(the session was focused). The first `--after` seconds (default 15) of the program, and
after each time the headset is put on, do not count: things load, and the runtime
changes its rate.

Where the flight recorder left a file beside the log (`-frames.jsonl`: every frame around
late ones and those the pilot marked), each of its stretches is listed with what grew.

`--list FILE` keeps one line per flight (JSON lines; a log read again replaces its
line) and prints all of them as a table: the flights as a series. `--hz` is the
headset's rate where the log does not say it.
"""
from __future__ import annotations

import argparse
import json
import re
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import viper_log  # noqa: E402
from viper_log import Snapshot, Window  # noqa: E402

_STARTED = re.compile(r" session +viper .* started (\S+ \S+)")
_COMMAND = re.compile(r" session +command line: (.*)$")
_HEADSET = re.compile(r" xr +runtime .*, headset '(.*)'")
_EYE = re.compile(r" xr +eye image (\d+x\d+)")
_STATE = re.compile(r" xr +session ([a-z ]+)$")
_RATE = re.compile(r" frames late, .* at ([\d.]+) Hz")
# The time from frame to frame has changed: to what, and the GPU ms the log notes with it.
_PERIODS = (re.compile(r" xr +a frame only every ([\d.]+) ms from here \(\d+ periods\); gpu ([\d.]+) ms"),
            re.compile(r" xr +a frame every ([\d.]+) ms again; gpu ([\d.]+) ms"),
            # As logs said it up to 29 Dec 2026.
            re.compile(r" xr +the runtime's frame period is now ([\d.]+) ms, was [\d.]+; gpu ([\d.]+) ms"))
_MARK = re.compile(r" MARK \d+ by the user")
WINDOW_S = 5.0  # what a `perf` line covers
FULL_RATE_SLACK_HZ = 0.5  # a window this close to the headset's rate held it
FULL_RATE_SLACK = 1.05  # a time from frame to frame up to this much over the headset's is its own
GROUPS = ("scene", "clouds", "city")


def group_of(name: str) -> str:
    if name == "scene":
        return "scene"
    if name.startswith("clouds"):
        return "clouds"
    if name.startswith(("stress", "shadow")):
        return "city"  # its cull and its sun maps; its houses are drawn in `scene`
    return "rest"


def grouped(shot: Snapshot) -> dict[str, float]:
    groups = dict.fromkeys(GROUPS, 0.0)
    for name, ms in shot.passes.items():
        if group_of(name) != "rest":
            groups[group_of(name)] += ms
    groups["rest"] = shot.total_ms - sum(groups.values())
    return groups


def worn(lines: list[str], end_s: float) -> list[tuple[float, float]]:
    """From when to when the session was focused."""
    spans = []
    since = None
    for line in lines:
        found = _STATE.search(line)
        at = viper_log.stamp(line)
        if not found or at is None:
            continue
        if found.group(1) == "focused":
            since = at if since is None else since
        elif since is not None:
            spans.append((since, at))
            since = None
    return spans + ([(since, end_s)] if since is not None else [])


@dataclass
class Flight:
    name: str
    started: str
    command: str
    headset: str  # "" on a flat screen
    eye: str
    hz: float | None
    seconds: float  # of the log
    counted: list[tuple[float, float]]  # the spans of it that count
    shots: list[Snapshot]
    windows: list[Window]
    periods: list[tuple[float, float, float]]  # when the time from frame to frame changed, to what, GPU ms then
    marks: list[float]

    @property
    def window_on(self) -> bool:
        return bool(self.headset) and "--no-mirror" not in self.command.split()

    @property
    def minutes(self) -> float:
        return sum(end - start for start, end in self.counted) / 60.0

    def drops(self) -> list[tuple[float, float, float]]:
        """Each stretch at a lower rate than the headset's: from when to when, and the GPU ms as it began."""
        slowest_full_ms = FULL_RATE_SLACK * 1000.0 / self.hz
        found = []
        for start, end in self.counted:
            since = None
            for at, period_ms, gpu_ms in self.periods:
                if not start <= at <= end:
                    continue
                if period_ms > slowest_full_ms and since is None:
                    since = (at, gpu_ms)
                elif period_ms <= slowest_full_ms and since is not None:
                    found.append((since[0], at, since[1]))
                    since = None
            if since is not None:
                found.append((since[0], end, since[1]))
        return found

    def missed(self) -> tuple[float, float, int]:
        """Frames the headset wanted, frames it did not get, and windows that held its rate."""
        wanted = WINDOW_S * self.hz * len(self.windows)
        got = WINDOW_S * sum(min(w.fps, self.hz) for w in self.windows)
        return wanted, wanted - got, sum(w.fps >= self.hz - FULL_RATE_SLACK_HZ for w in self.windows)


def whole_windows(windows: list[Window]) -> list[Window]:
    """Without the one a program writes as it quits, over what is left of 5 s."""
    return [w for i, w in enumerate(windows) if i == 0 or w.at_s - windows[i - 1].at_s >= WINDOW_S]


def read_flight(path: Path, hz: float | None, after_s: float) -> Flight:
    lines = path.read_text(errors="replace").splitlines()

    def first(pattern: re.Pattern) -> str:
        return next((m.group(1) for m in map(pattern.search, lines) if m), "")

    end_s = max((s for s in map(viper_log.stamp, lines) if s is not None), default=0.0)
    headset = first(_HEADSET)
    counted = [(start + after_s, end) for start, end in (worn(lines, end_s) if headset else [(0.0, end_s)])
               if end > start + after_s]

    def counts(at: float, lead: float = 0.0) -> bool:
        """Whether a moment lies in the time that counts, and the `lead` seconds before it too."""
        return any(start + lead <= at <= end for start, end in counted)

    def noted(*patterns: re.Pattern) -> list[tuple[float, re.Match]]:
        found = ((viper_log.stamp(line), next(filter(None, (p.search(line) for p in patterns)), None))
                 for line in lines)
        return [(at, m) for at, m in found if m and at is not None and counts(at)]

    rate = first(_RATE)
    return Flight(
        name=path.name, started=first(_STARTED), command=first(_COMMAND), headset=headset, eye=first(_EYE),
        hz=float(rate) if rate else hz, seconds=end_s, counted=counted,
        shots=[s for s in viper_log.read_snapshots(lines) if counts(s.at_s)],
        windows=[w for w in whole_windows(viper_log.read_windows(lines)) if counts(w.at_s, WINDOW_S)],
        periods=[(at, float(m.group(1)), float(m.group(2))) for at, m in noted(*_PERIODS)],
        marks=[at for at, _ in noted(_MARK)])


def clock(seconds: float) -> str:
    return f"{int(seconds // 60)}:{int(seconds % 60):02d}"


def summary(flight: Flight) -> dict:
    """The flight's line in the list."""
    line: dict = {"log": flight.name, "started": flight.started, "minutes": round(flight.minutes, 1),
                  "headset": flight.headset, "hz": flight.hz, "window": flight.window_on,
                  "settings": flight.shots[-1].settings if flight.shots else ""}
    if flight.shots:
        totals = [s.total_ms for s in flight.shots]
        line.update(gpu_typical=round(statistics.median(totals), 2), gpu_most=round(max(totals), 2))
        for group in GROUPS:
            line[group] = round(statistics.median(grouped(s)[group] for s in flight.shots), 2)
    if flight.headset and flight.hz and flight.windows:
        wanted, missed, _ = flight.missed()
        drops = flight.drops()
        line.update(missed_percent=round(100 * missed / wanted, 1), times_down=len(drops),
                    seconds_lower=round(sum(end - start for start, end, _ in drops)))
    return line


def head(flight: Flight) -> list[str]:
    where = "flat screen"
    if flight.headset:
        where = (f"{flight.minutes:.1f} of them in the headset ({flight.headset}"
                 + (f", {flight.hz:g} Hz" if flight.hz else "") + f", {flight.eye} per eye), "
                 f"desktop window {'on' if flight.window_on else 'off'}")
    lines = [f"{flight.name}: {flight.started}, {flight.seconds / 60:.1f} min, {where}", f"  {flight.command}"]
    settings: list[tuple[float, str]] = []
    for s in flight.shots:
        if s.settings and (not settings or settings[-1][1] != s.settings):
            settings.append((s.at_s, s.settings))
    return lines + [f"  settings{' from ' + clock(at) if i else ''}: {text}" for i, (at, text) in enumerate(settings)]


def gpu_times(flight: Flight) -> list[str]:
    def row(title: str, ms: list[float]) -> str:
        return f"  {title:12} {statistics.median(ms):8.2f} {viper_log.percentile(ms, 90):14.2f} {max(ms):7.2f}"

    groups = [grouped(s) for s in flight.shots]
    lines = ["", f"GPU time, ms: {len(flight.shots)} looks, one every 5 s",
             f"  {'':12} {'typical':>8} {'9 in 10 under':>14} {'most':>7}",
             row("whole frame", [s.total_ms for s in flight.shots])]
    lines += [row(group, [g[group] for g in groups]) for group in (*GROUPS, "rest")]

    def largest(passes: dict[str, float]) -> str:
        return ", ".join(f"{name} {ms:.2f}" for name, ms in sorted(passes.items(), key=lambda p: -p[1])[:6])

    heaviest = max(flight.shots, key=lambda s: s.total_ms)
    lines.append(f"  heaviest at {clock(heaviest.at_s)}, {heaviest.total_ms:.2f}: {largest(heaviest.passes)}")
    peaks: dict[str, float] = {}
    for s in flight.shots:
        for name, ms in s.peaks.items():
            peaks[name] = max(peaks.get(name, 0.0), ms)
    return lines + ([f"  longest single passes: {largest(peaks)}"] if peaks else [])


def frame_rate(flight: Flight) -> list[str]:
    if not flight.headset or not flight.windows:
        return []
    if not flight.hz:
        return ["", "The log does not say the headset's rate: give --hz for the frame rate."]
    wanted, missed, held = flight.missed()
    lines = ["", f"Frame rate: {held} of {len(flight.windows)} windows of 5 s held {flight.hz:g} Hz; "
                 f"{missed:.0f} of {wanted:.0f} frames missed ({100 * missed / wanted:.1f} %)"]
    drops = flight.drops()
    if drops:
        at_drop = [gpu for _, _, gpu in drops]
        lines.append(f"  the rate dropped {len(drops)} times, {sum(end - start for start, end, _ in drops):.0f} s in "
                     f"all; GPU time as it dropped: typical {statistics.median(at_drop):.1f}, least "
                     f"{min(at_drop):.1f} ms")
    return lines


def minute_by_minute(flight: Flight) -> list[str]:
    with_rate = bool(flight.headset and flight.hz)
    lines = ["", "Minute by minute (GPU ms)",
             f"  {'min':>4} {'typical':>8} {'most':>6}   {'scene':>6} {'clouds':>6} {'city':>6} {'rest':>6}"
             + (f"   {'lowest fps':>10} {'drops':>6}" if with_rate else "")]
    drops = flight.drops() if with_rate else []
    for minute in sorted({int(s.at_s // 60) for s in flight.shots}):
        totals = [s.total_ms for s in flight.shots if int(s.at_s // 60) == minute]
        groups = [grouped(s) for s in flight.shots if int(s.at_s // 60) == minute]
        line = (f"  {minute:4d} {statistics.median(totals):8.2f} {max(totals):6.2f}   "
                + " ".join(f"{statistics.median(g[group] for g in groups):6.2f}" for group in (*GROUPS, "rest")))
        if with_rate:
            fps = [w.fps for w in flight.windows if int(w.at_s // 60) == minute]
            line += (f"   {min(fps):10.1f}" if fps else f"   {'':10}") + \
                    f" {sum(int(start // 60) == minute for start, _, _ in drops):6d}"
        lines.append(line)
    return lines


def stretch(frames: list[viper_log.Recorded]) -> list[str]:
    """One stretch of the flight recorder: its first second against the last frames before the first late one,
    or against its heaviest frames if none was late."""
    spans = [f.gpu.span_ms for f in frames]
    missed = sum(f.missed for f in frames)
    lines = [f"  {clock(frames[0].at_s)} for {frames[-1].at_s - frames[0].at_s:.1f} s: {len(frames)} frames, {missed} "
             f"missed; GPU typical {statistics.median(spans):.2f}, most {max(spans):.2f} ms"]
    first = frames[:75]
    late = next((i for i, f in enumerate(frames) if f.missed), None)
    if late is not None and late < len(first) + 15:
        return lines + [f"    late from the start; seen at the first: {frames[late].seen}"]
    then = frames[late - 15:late] if late is not None else sorted(frames, key=lambda f: -f.gpu.span_ms)[:15]

    def typical(some: list[viper_log.Recorded], name: str) -> float:
        return statistics.median(f.gpu.passes.get(name, 0.0) for f in some)

    grew = sorted(((typical(then, n) - typical(first, n), n) for n in {n for f in frames for n in f.gpu.passes}),
                  reverse=True)
    span = [statistics.median(f.gpu.span_ms for f in some) for some in (first, then)]
    lines.append(f"    first second {span[0]:.2f} ms, {'before the first late frame' if late is not None else 'heaviest'}"
                 f" {span[1]:.2f}: " + (", ".join(f"{n} +{ms:.2f}" for ms, n in grew[:5] if ms >= 0.05) or "nothing grew"))
    worst = max(frames, key=lambda f: f.gpu.span_ms)
    return lines + [f"    heaviest frame, {worst.gpu.span_ms:.2f} ms: {worst.seen}"]


def recorded(log: Path) -> list[str]:
    path = viper_log.recorded_path(log)
    stretches = viper_log.read_recorded(path) if path.exists() else []
    return ["", f"Recorded frame by frame ({path.name})"] + [text for s in stretches for text in stretch(s)] \
        if stretches else []


def report(flight: Flight) -> list[str]:
    if not flight.shots:
        return head(flight) + ["  no look at the GPU that counts in this log: too short, or the headset was never worn"]
    marks = ["", "Marked by the pilot at " + ", ".join(clock(m) for m in flight.marks)] if flight.marks else []
    return head(flight) + gpu_times(flight) + frame_rate(flight) + marks + minute_by_minute(flight)


def table(flights: list[dict]) -> list[str]:
    columns = (("gpu_typical", "typical", 8, 2), ("gpu_most", "most", 6, 2), ("scene", "scene", 6, 2),
               ("clouds", "clouds", 6, 2), ("city", "city", 6, 2), ("missed_percent", "missed %", 8, 1),
               ("times_down", "drops", 5, 0), ("seconds_lower", "s lower", 7, 0))
    out = [f"{'started':16} {'min':>5} " + " ".join(f"{title:>{width}}" for _, title, width, _ in columns)
           + f" {'window':>6}  settings"]
    for f in flights:
        # A flat screen has no rate to miss, a log without a look at the GPU no times.
        numbers = " ".join(f"{f[key]:{width}.{digits}f}" if key in f else " " * width
                           for key, _, width, digits in columns)
        window = ("on" if f["window"] else "off") if f["headset"] else ""
        out.append(f"{f['started'][:16]:16} {f['minutes']:5.1f} {numbers} {window:>6}  {f['settings']}")
    return out


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", type=Path, nargs="*")
    parser.add_argument("--list", type=Path, help="one line per flight is kept here, and all are printed")
    parser.add_argument("--hz", type=float, help="the headset's rate, where the log does not say it")
    parser.add_argument("--after", type=float, default=15.0,
                        help="seconds that do not count: of the program, and each time the headset is put on "
                             "(default 15)")
    args = parser.parse_args(argv)
    if not args.logs and not args.list:
        parser.print_usage(sys.stderr)
        return 2
    listed = {}
    if args.list and args.list.exists():
        listed = {f["log"]: f for f in map(json.loads, args.list.read_text().splitlines())}
    for path in args.logs:
        flight = read_flight(path, args.hz, args.after)
        print("\n".join(report(flight) + recorded(path)), end="\n\n")
        listed[flight.name] = summary(flight)
    if args.list:
        flights = sorted(listed.values(), key=lambda f: f["started"])
        args.list.write_text("".join(json.dumps(f) + "\n" for f in flights))
        print("\n".join(table(flights)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
