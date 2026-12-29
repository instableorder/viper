#!/usr/bin/env python3
"""A map of a weather model that can be moved through time, as one HTML file for a browser.

  viper_weather data/climate/nevada.csv --map nevada.json --from 2026-01-10T00:00 --hours 168
  map.py OUT.html nevada.json [iceland.json ...]
  map.py --sheet OUT.jpg nevada.json [--every 6]     the same pictures side by side, to look through

Left the region, right the theatre close by; below what comes to the airfield, and what a forecast of the
first hour said. Needs numpy and Pillow.
"""

import argparse
import base64
import datetime
import io
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SIDE = 520  # pixels of a map
CHART = (1060, 150)
FIELDS = ("low", "middle", "high", "heaped", "rain", "storm", "sight", "pressure", "east", "north")
COARSE = ("pressure", "east", "north")
HOUR = ("low", "low_base", "low_top", "heaped", "middle", "middle_base", "high", "high_base", "rain", "showers",
        "storm", "sight", "pressure", "temperature", "dew_point", "east", "north", "gusts")

# Rough outlines and places, to know where one is (latitude, longitude).
PLACES = {
    "nevada": {
        "sea": [(43, -126), (43, -124.3), (42, -124.2), (40.4, -124.4), (38.9, -123.7), (37.8, -122.5), (36.6, -121.9),
                (35.6, -121.1), (34.5, -120.5), (34, -118.8), (33.7, -118.2), (32.6, -117.1), (31, -116.3), (30, -115.8),
                (28, -114.3), (28, -126)],
        "land": None,
        "box": (35.5, 38.0, -117.5, -114.5),
        "towns": {"Nellis": (36.236, -115.034), "Tonopah": (38.07, -117.23), "Beatty": (36.91, -116.76),
                  "St George": (37.10, -113.58), "Kingman": (35.19, -114.05), "Los Angeles": (34.05, -118.24),
                  "San Francisco": (37.77, -122.42), "Salt Lake": (40.76, -111.89), "Phoenix": (33.45, -112.07)},
        "hours": -8, "inches": True,
    },
    "iceland": {
        "sea": None,
        "land": [(63.80, -22.70), (64.08, -22.70), (64.00, -22.30), (64.17, -21.95), (64.35, -21.75), (64.30, -22.10),
                 (64.55, -22.0), (64.75, -22.6), (64.73, -23.8), (64.88, -24.05), (64.95, -23.4), (65.05, -22.6),
                 (65.0, -21.9), (65.3, -22.3), (65.45, -22.0), (65.5, -23.2), (65.50, -24.53), (65.9, -24.0),
                 (66.2, -23.2), (66.46, -22.9), (66.42, -22.3), (66.1, -21.7), (65.7, -21.4), (65.4, -21.2),
                 (65.65, -20.9), (65.75, -20.3), (66.1, -20.3), (65.8, -19.7), (66.15, -19.0), (66.1, -18.5),
                 (65.75, -18.1), (66.15, -17.9), (66.05, -17.3), (66.52, -16.3), (66.2, -15.4), (66.38, -14.6),
                 (66.1, -14.9), (65.75, -14.5), (65.5, -13.7), (65.1, -13.6), (64.7, -14.1), (64.4, -14.6),
                 (64.25, -15.2), (64.0, -16.2), (63.8, -16.9), (63.75, -17.8), (63.5, -18.2), (63.40, -19.0),
                 (63.53, -20.1), (63.80, -20.9), (63.83, -21.5), (63.85, -22.2)],
        "box": None,
        "towns": {"Keflavik": (63.985, -22.605), "Akureyri": (65.68, -18.1), "Hofn": (64.27, -15.2),
                  "Isafjordur": (66.07, -23.13), "Egilsstadir": (65.28, -14.4)},
        "hours": 0, "inches": False,
    },
}

RAIN = [(0.15, (120, 190, 120)), (0.6, (60, 160, 70)), (2.0, (245, 220, 60)), (5.0, (250, 150, 40)), (12.0, (225, 50, 40)),
        (30.0, (170, 30, 120))]


def font(size: int) -> ImageFont.FreeTypeFont:
    for name in ("DejaVuSans.ttf", "NotoSans-Regular.ttf", "LiberationSans-Regular.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


SMALL, TEXT = font(11), font(13)


class Model:
    def __init__(self, path: Path):
        self.name = path.stem
        d = json.loads(path.read_text())
        self.latitude, self.longitude, self.elevation = d["latitude"], d["longitude"], d["elevation"]
        self.start, self.hours, self.views, self.fronts = d["from"], d["hours"], d["views"], d["fronts"]
        self.airfield = [dict(zip(HOUR, h)) for h in d["airfield"]]
        self.forecast = [dict(zip(HOUR, h)) for h in d["forecast"]]
        self.place = next((p for n, p in PLACES.items() if self.name.startswith(n)), None)
        self.across = 111.2 * math.cos(math.radians(self.latitude))
        rng = np.random.default_rng(4)
        # A pattern that `cover` of lies under, to draw heaps as heaps.
        blobs = Image.fromarray((rng.random((96, 96)) * 255).astype(np.uint8)).resize((SIDE, SIDE), Image.BICUBIC)
        order = np.asarray(blobs, float).ravel().argsort().argsort()
        self.blobs = (order / order.size).reshape(SIDE, SIDE)

    def time(self, hour: int) -> datetime.datetime:
        return datetime.datetime(2000, 1, 1, 12) + datetime.timedelta(days=self.start, hours=hour)

    def fields(self, view: int, hour: int) -> dict[str, np.ndarray]:
        side = self.views[view]["side"]
        out = {}
        for name, text in zip(FIELDS, self.views[view]["steps"][hour]):
            n = side // 4 if name in COARSE else side
            a = np.frombuffer(bytes.fromhex(text), np.uint8).reshape(n, n).astype(np.float32) / 255
            out[name] = np.asarray(Image.fromarray(a).resize((SIDE, SIDE), Image.BICUBIC))
        return out

    def pixel(self, view: int, latitude: float, longitude: float) -> tuple[float, float]:
        return self.pixel_km(view, (longitude - self.longitude) * self.across, (latitude - self.latitude) * 111.2)

    def pixel_km(self, view: int, x: float, y: float) -> tuple[float, float]:
        k = SIDE / self.views[view]["km"]
        return SIDE / 2 + x * k, SIDE / 2 - y * k

    def ground(self, view: int) -> Image.Image:
        p = self.place
        sea, land = (62, 92, 122), (150, 132, 104) if p and p["land"] is None else (112, 124, 98)
        im = Image.new("RGB", (SIDE, SIDE), sea if p and p["land"] else land)
        if p:
            for outline, colour in ((p["land"], land), (p["sea"], sea)):
                if outline:
                    ImageDraw.Draw(im).polygon([self.pixel(view, *q) for q in outline], fill=colour)
        return im

    def map(self, view: int, hour: int) -> Image.Image:
        f = self.fields(view, hour)
        rgb = np.asarray(self.ground(view), float)

        def over(share, colour):
            nonlocal rgb
            share = np.clip(share, 0, 1)[..., None]
            rgb = rgb * (1 - share) + np.asarray(colour, float) * share

        rain = (np.clip(f["rain"], 0, 1) * 6) ** 2
        cover, heaped = np.clip(f["low"], 0, 1), np.clip(f["heaped"], 0, 1)
        heaps = np.clip((cover - self.blobs) * 9, 0, 1)
        over(0.93 * ((1 - heaped) * cover + heaped * heaps), (226, 228, 232))
        over(0.80 * f["middle"], (205, 208, 214))
        over(0.42 * f["high"], (250, 251, 255))
        for least, colour in RAIN:
            over(0.78 * (rain > least), colour)
        foggy = np.exp(np.clip(f["sight"], 0, 1) * math.log(1000)) * 0.2 < 1.5
        over(0.6 * (foggy & (rain < 0.5)), (235, 210, 130))
        over(0.95 * (f["storm"] > 0.3), (200, 0, 200))
        p = 940 + f["pressure"] * 110
        lines = np.zeros((SIDE, SIDE), bool)
        level = np.floor(p / 4)
        lines[:-1] |= level[:-1] != level[1:]
        lines[:, :-1] |= level[:, :-1] != level[:, 1:]
        over(0.55 * lines, (20, 20, 30))
        im = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))
        d = ImageDraw.Draw(im)
        for y in range(SIDE // 12, SIDE, SIDE // 6):
            for x in range(SIDE // 12, SIDE, SIDE // 6):
                e, n = f["east"][y, x] * 80 - 40, f["north"][y, x] * 80 - 40
                tip = (x + 2.0 * e, y - 2.0 * n)
                d.line([(x, y), tip], fill=(25, 40, 120), width=2)
                d.ellipse([x - 2, y - 2, x + 2, y + 2], fill=(25, 40, 120))
                if (x // (SIDE // 6) + y // (SIDE // 6)) % 2 == 0:
                    d.text((x + 5, y + 4), f"{p[y, x]:.0f}", fill=(20, 20, 30), font=SMALL)
        for front in self.fronts[hour]:
            self.draw_front(d, view, front)
        if self.place:
            for name, at in self.place["towns"].items():
                x, y = self.pixel(view, *at)
                if 0 < x < SIDE and 0 < y < SIDE:
                    d.rectangle([x - 2, y - 2, x + 2, y + 2], fill="black")
                    d.text((x + 5, y - 13), name, fill="black", font=TEXT, stroke_width=2, stroke_fill=(255, 255, 255))
            if self.place["box"]:
                s, n, w, e = self.place["box"]
                d.rectangle([*self.pixel(view, n, w), *self.pixel(view, s, e)], outline=(180, 30, 30))
        return im

    def draw_front(self, d: ImageDraw.ImageDraw, view: int, front: list) -> None:
        kind, _, *flat = front
        points = [self.pixel_km(view, flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        colour = ((210, 30, 30), (30, 50, 210), (140, 30, 160))[kind]
        d.line(points, fill=colour, width=3)
        gone = 0.0
        for a, b in zip(points, points[1:]):
            step = math.dist(a, b)
            gone += step
            if gone < 34 or step == 0:
                continue
            gone = 0.0
            ux, uy = (b[0] - a[0]) / step, (b[1] - a[1]) / step
            fx, fy = uy, -ux  # to the left of the line: the way the front moves
            tip = (b[0] + 9 * fx, b[1] + 9 * fy)
            if kind == 0:
                d.pieslice([b[0] - 6, b[1] - 6, b[0] + 6, b[1] + 6], math.degrees(math.atan2(uy, ux)) - 180,
                           math.degrees(math.atan2(uy, ux)), fill=colour)
            else:
                d.polygon([(b[0] - 6 * ux, b[1] - 6 * uy), (b[0] + 6 * ux, b[1] + 6 * uy), tip], fill=colour)

    def chart(self, hours: list[dict], title: str) -> Image.Image:
        w, h = CHART
        im = Image.new("RGB", CHART, (112, 150, 196))
        d = ImageDraw.Draw(im, "RGBA")
        width = w / len(hours)
        floor = h - 32

        def at(metres: float) -> float:
            return floor - (floor - 14) * min(math.sqrt(max(metres - self.elevation, 0) / 11000), 1)

        for i, q in enumerate(hours):
            x = (i * width, (i + 1) * width)
            for name, base, top, shade in (("high", q["high_base"], q["high_base"] + 900, 250),
                                           ("middle", q["middle_base"], q["middle_base"] + 1800, 215),
                                           ("low", q["low_base"], q["low_top"], 235)):
                if q[name] > 0.03:
                    d.rectangle([x[0], at(top), x[1], at(base)], fill=(shade, shade, shade, int(235 * q[name])))
            if q["rain"] > 0.1:
                colour = next(c for least, c in reversed(RAIN) if q["rain"] > least or least == RAIN[0][0])
                d.rectangle([x[0], floor - 5 - 9 * math.sqrt(q["rain"]), x[1], floor], fill=(*colour, 230))
            if q["showers"] > 0.15 and q["rain"] <= 0.1:
                d.rectangle([x[0], floor - 4, x[1], floor], fill=(120, 190, 120, 200))
            if q["storm"] > 0.1:
                d.rectangle([x[0], 14, x[1], floor], fill=(200, 0, 200, 90))
            if q["sight"] < 1.5:
                d.rectangle([x[0], floor - 9, x[1], floor], fill=(235, 210, 130, 255))
        d.rectangle([0, floor, w, h], fill=(245, 245, 245, 255))
        for name, scale, colour in (("gusts", 1.944, (230, 120, 120)), ("wind", 1.944, (170, 20, 20))):
            speeds = [q["gusts"] if name == "gusts" else math.hypot(q["east"], q["north"]) for q in hours]
            d.line([((i + 0.5) * width, floor - 1.6 * v * scale) for i, v in enumerate(speeds)], fill=colour, width=1)
        for i, q in enumerate(hours):
            t = self.time(i) + datetime.timedelta(hours=self.place["hours"] if self.place else 0)
            if t.hour == 0:
                d.line([(i * width, 0), (i * width, h)], fill=(40, 40, 40, 160))
                d.text((i * width + 3, floor + 15), t.strftime("%a %d %b"), fill="black", font=SMALL)
            if t.hour % 12 == 6:
                d.text((i * width - 8, floor + 1), f"{q['temperature']:.0f}°", fill=(120, 40, 0), font=SMALL)
        d.text((5, 0), title, fill="white", font=TEXT, stroke_width=1, stroke_fill="black")
        return im

    def report(self, q: dict, hour: int) -> str:
        """As an airfield reports it (METAR)."""
        speed = math.hypot(q["east"], q["north"]) * 1.944
        wind = f"{(math.degrees(math.atan2(-q['east'], -q['north'])) + 360) % 360 / 10:.0f}0"
        wind = ("360" if wind == "00" else wind.zfill(3)) + f"{speed:02.0f}"
        wind = "00000" if speed < 1.5 else wind + (f"G{q['gusts'] * 1.944:.0f}" if q["gusts"] * 1.944 - speed >= 10 else "")
        inches = bool(self.place and self.place["inches"])
        miles = q["sight"] / 1.609
        sight = (("10SM" if miles >= 10 else f"{miles:.0f}SM" if miles >= 1 else "1/2SM" if miles > 0.35 else "1/4SM") if inches
                 else "9999" if q["sight"] >= 10 else f"{int(q['sight'] * 10) * 100:04d}")
        weather = ""
        if q["rain"] > 0.1:
            weather = " " + ("-" if q["rain"] < 1.5 else "+" if q["rain"] > 6 else "") + \
                ("TS" if q["storm"] > 0.1 else "SH" if q["heaped"] > 0.6 else "") + ("SN" if q["temperature"] < 0.8 else "RA")
        elif q["storm"] > 0.1:
            weather = " VCTS"
        elif q["showers"] > 0.25:
            weather = " VCSH"
        if q["sight"] < 1:
            weather += " FG"
        clouds = ""
        for name in ("low", "middle", "high"):
            if q[name] > 0.06:
                feet = max((q[name + "_base"] - self.elevation) / 0.3048, 0)
                share = "FEW" if q[name] < 0.28 else "SCT" if q[name] < 0.53 else "BKN" if q[name] < 0.90 else "OVC"
                deep = q["low_top"] - q["low_base"] if name == "low" and q["heaped"] > 0.5 else 0
                clouds += f" {share}{round(feet / 100):03d}" + ("CB" if deep > 6000 else "TCU" if deep > 2600 else "")
        def degrees(v): return ("M" if round(v) < 0 else "") + f"{abs(round(v)):02d}"
        pressure = f"A{q['pressure'] * 2.953:.0f}" if inches else f"Q{q['pressure']:04.0f}"
        code = "KLSV" if inches else "BIKF"
        return (f"{code} {self.time(hour):%d%H%M}Z {wind}KT {sight}{weather}{clouds or ' SKC'} "
                f"{degrees(q['temperature'])}/{degrees(q['dew_point'])} {pressure}")


def encoded(im: Image.Image, quality: int) -> str:
    out = io.BytesIO()
    im.save(out, "WEBP", quality=quality, method=2)
    return "data:image/webp;base64," + base64.b64encode(out.getvalue()).decode()


PAGE = """<!doctype html><meta charset="utf-8"><title>Weather</title>
<style>body{font:14px sans-serif;background:#23262b;color:#eee;margin:14px;width:1062px}
img{display:block}.maps{display:flex;gap:20px}.charts{position:relative}#now{position:absolute;top:0;bottom:0;width:2px;background:#fd0}
input[type=range]{width:100%}button,select{font-size:14px}code{font-size:14px;color:#ffe9a0}.key{color:#aaa;font-size:12px}
.key i{display:inline-block;width:11px;height:11px;margin:0 3px 0 9px}</style>
<p><select id="which"></select> <button id="play">Play</button> <b id="when"></b></p>
<input type="range" id="hour" min="0" value="0">
<div class="maps"><img id="wide" width="520" height="520"><img id="near" width="520" height="520"></div>
<p class="key"><i style="background:#e2e4e8"></i>cloud<i style="background:#78be78"></i>light rain<i style="background:#f5dc3c"></i>rain
<i style="background:#e13228"></i>pouring<i style="background:#c800c8"></i>storm<i style="background:#ebd282"></i>fog
&nbsp; red line: warm front, blue: cold front, purple: both in one. Arrows: wind. Thin lines: equal pressure. Red box: the theatre.</p>
<p>Now: <code id="report"></code><br>Forecast of the first hour for this time: <code id="expected"></code></p>
<div class="charts"><img id="real"><div style="height:8px"></div><img id="said"><div id="now"></div></div>
<p class="key">Height is up to 11 km, stretched near the ground. Red lines: wind and gusts. Coloured bars at the bottom: rain. Pale green: a chance of showers.</p>
<script>const DATA=/*DATA*/;let w=0,timer=null;const $=i=>document.getElementById(i);
DATA.forEach((d,i)=>$("which").add(new Option(d.name,i)));
function show(){const d=DATA[w],h=+$("hour").value;$("wide").src=d.wide[h];$("near").src=d.near[h];$("when").textContent=d.time[h];
$("report").textContent=d.report[h];$("expected").textContent=d.expected[h];$("now").style.left=(h+.5)*1060/d.wide.length+"px"}
function pick(){const d=DATA[w];$("hour").max=d.wide.length-1;$("real").src=d.real;$("said").src=d.said;show()}
$("which").onchange=e=>{w=+e.target.value;pick()};$("hour").oninput=show;
$("play").onclick=()=>{if(timer){clearInterval(timer);timer=null;$("play").textContent="Play"}else{$("play").textContent="Stop";
timer=setInterval(()=>{const r=$("hour");r.value=+r.value>=+r.max?0:+r.value+1;show()},140)}};pick()</script>"""


def page(models: list[Model]) -> str:
    data = []
    for m in models:
        hours = range(m.hours + 1)
        shift = datetime.timedelta(hours=m.place["hours"] if m.place else 0)
        data.append({
            "name": m.name,
            "wide": [encoded(m.map(0, h), 62) for h in hours],
            "near": [encoded(m.map(1, h), 62) for h in hours],
            "time": [f"{m.time(h) + shift:%A %d %B, %H:%M} local time" for h in hours],
            "report": [m.report(m.airfield[h], h) for h in hours],
            "expected": [m.report(m.forecast[h], h) for h in hours],
            "real": encoded(m.chart(m.airfield, "At the airfield, as it comes"), 90),
            "said": encoded(m.chart(m.forecast, "The same as forecast in the first hour"), 90)})
    return PAGE.replace("/*DATA*/", json.dumps(data))


def sheet(m: Model, every: int) -> Image.Image:
    hours = list(range(0, m.hours + 1, every))[:12]
    columns, size = 4, 380
    rows = -(-len(hours) // columns)
    out = Image.new("RGB", (columns * size, rows * (size + 18) + 2 * (CHART[1] + 6)), "white")
    d = ImageDraw.Draw(out)
    for i, h in enumerate(hours):
        x, y = i % columns * size, i // columns * (size + 18)
        out.paste(m.map(0, h).resize((size - 4, size - 4)), (x, y + 18))
        near = m.map(1, h).resize((150, 150))
        out.paste(near, (x + size - 156, y + size - 140))
        d.text((x + 4, y + 2), f"{m.time(h):%a %d %b %H}Z   inset: the theatre", fill="black", font=TEXT)
    y = rows * (size + 18)
    out.paste(m.chart(m.airfield, "At the airfield, as it comes"), (0, y + 2))
    out.paste(m.chart(m.forecast, "The same as forecast in the first hour"), (0, y + CHART[1] + 6))
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out", type=Path)
    parser.add_argument("models", nargs="+", type=Path)
    parser.add_argument("--sheet", action="store_true")
    parser.add_argument("--every", type=int, default=6)
    args = parser.parse_args()
    models = [Model(p) for p in args.models]
    if args.sheet:
        sheet(models[0], args.every).save(args.out, quality=88)
    else:
        args.out.write_text(page(models))


if __name__ == "__main__":
    main()
