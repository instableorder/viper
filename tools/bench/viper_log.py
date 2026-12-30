"""What `viper` writes about its GPU times, read in one way by every tool here.

    rows       the JSON lines of `--bench-out` and `--views-out` (tests/bench/README.md)
    frames     one record per drawn frame: a log written with `--spike-ms`, or a
               `--bench-series` file
    snapshots  the `render gpu` line a log gets every 5 s: each pass's smoothed time
               just then, and its peak since the line before
    windows    the `perf` line a log gets every 5 s: frames a second over those 5 s

Medians and percentiles are those of the bench (engine/bench: nearest rank, always one
of the samples).
"""
from __future__ import annotations

import json
import math
import re
import statistics
from dataclasses import dataclass
from pathlib import Path

_STAMP = re.compile(r"^\[\s*([\d.]+)\]")
# A pass and its ms. Names may end in a number (`shadow cull 0`), times always have decimals.
_PASS = re.compile(r"([a-z][a-z0-9_() ]*?) (\d+\.\d+)(?= |$)")
_SNAPSHOT = re.compile(r" render +gpu ([\d.]+) ms:(.*)$")
_WINDOW = re.compile(r"\| ([\d.]+) fps, frame mean ")


def percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    rank = max(math.ceil(p / 100.0 * len(ordered)), 1)
    return ordered[min(rank, len(ordered)) - 1]


def median(values: list[float]) -> float:
    return statistics.median(values) if values else 0.0


def stamp(line: str) -> float | None:
    """Seconds since the program started, of a log line."""
    found = _STAMP.match(line)
    return float(found.group(1)) if found else None


def passes_of(text: str) -> dict[str, float]:
    """`name ms name ms ...` as the log prints it. A name that comes twice (one pass per
    eye) is summed."""
    times: dict[str, float] = {}
    for found in _PASS.finditer(text):
        name = found.group(1).strip()
        times[name] = times.get(name, 0.0) + float(found.group(2))
    return times


@dataclass
class Measured:
    """GPU time of one view or one flight in one run, ms."""

    frame: dict[str, float]  # the whole frame: "median" and "p99"
    passes: dict[str, float]  # the median of each pass


def read_rows(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def measured_row(row: dict) -> Measured:
    passes: dict[str, float] = {}
    for p in row["passes"]:
        passes[p["name"]] = passes.get(p["name"], 0.0) + float(p["median_ms"])
    total = row["total"]
    # Rows from before the bench wrote the 99th percentile have none.
    return Measured({"median": float(total["median_ms"]),
                     "p99": float(total.get("p99_ms", "nan"))}, passes)


@dataclass
class Frame:
    span_ms: float
    passes: dict[str, float]


def read_frames(path: Path, skip_frames: int) -> list[Frame]:
    """Every drawn frame but the first `skip_frames`."""
    frames = []
    for line in path.read_text(errors="replace").splitlines():
        start = line.find('{"frame":')
        if start < 0:
            continue
        record = json.loads(line[start:])
        if record["frame"] < skip_frames:
            continue
        passes: dict[str, float] = {}
        for p in record["passes"]:
            passes[p["name"]] = passes.get(p["name"], 0.0) + float(p["ms"])
        frames.append(Frame(float(record["span_ms"]), passes))
    return frames


def measured_frames(frames: list[Frame]) -> Measured:
    """A pass that did not run in a frame cost nothing there, as in a bench row."""
    spans = [f.span_ms for f in frames]
    names = {name for f in frames for name in f.passes}
    return Measured({"median": median(spans), "p99": percentile(spans, 99.0)},
                    {name: median([f.passes.get(name, 0.0) for f in frames]) for name in names})


@dataclass
class Snapshot:
    at_s: float
    total_ms: float
    passes: dict[str, float]
    peaks: dict[str, float]
    settings: str  # "" in logs from before the line had them


@dataclass
class Window:
    at_s: float  # its end
    fps: float


def read_snapshots(lines: list[str]) -> list[Snapshot]:
    snapshots = []
    for line in lines:
        found = _SNAPSHOT.search(line)
        at = stamp(line)
        if not found or at is None:
            continue
        parts = found.group(2).split(";")
        settings = next((p.split("settings:", 1)[1].strip() for p in parts if "settings:" in p), "")
        peaks = next((p.split("line:", 1)[1] for p in parts if "peak since last line:" in p), "")
        snapshots.append(Snapshot(at, float(found.group(1)), passes_of(parts[0].strip()),
                                  passes_of(peaks.strip()), settings))
    return snapshots


def read_windows(lines: list[str]) -> list[Window]:
    windows = []
    for line in lines:
        found = _WINDOW.search(line)
        at = stamp(line)
        if found and at is not None:
            windows.append(Window(at, float(found.group(1))))
    return windows
