#!/usr/bin/env python3
"""Cycle model of a mixed-flow afterburning turbofan (offline tool).

Own derivation from the conservation laws; see tools/fm_engine/README.md for
the equations, the assumptions and the sources of every input. Nothing here
is fitted to flight results: the two unpublished temperatures (turbine inlet
and afterburner exit) are solved so that the model meets the two published
sea-level static ratings, and everything else follows.

Stations: 0 free stream, 2 fan face, 13 fan exit (core and bypass), 3
compressor exit, 4 burner exit, 45 between the turbines, 5 low-pressure
turbine exit, 16 bypass duct at the mixer, 6A mixed, 7 afterburner exit,
9 nozzle exit.
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass, field
from pathlib import Path

G0 = 9.80665
R_AIR = 287.05287
GAMMA_C = 1.4
CP_C = GAMMA_C * R_AIR / (GAMMA_C - 1.0)
LBF = 4.4482216152605
LB = 0.45359237


def isa(h_geopotential: float, d_temp: float = 0.0):
    """ISA temperature (K) and pressure (Pa) to 20 km geopotential altitude."""
    if h_geopotential <= 11000.0:
        t = 288.15 - 0.0065 * h_geopotential
        p = 101325.0 * (t / 288.15) ** (G0 / (0.0065 * R_AIR))
    else:
        t = 216.65
        p = 22632.06 * math.exp(-G0 * (h_geopotential - 11000.0) / (R_AIR * t))
    return t + d_temp, p


def geopotential(z: float) -> float:
    """Geopotential altitude from geometric height (as engine/fm atmosphere)."""
    return 6356766.0 * z / (6356766.0 + z)


def normal_shock_recovery(mach: float, gamma: float = GAMMA_C) -> float:
    """Total pressure ratio across a normal shock (1 below Mach 1)."""
    if mach <= 1.0:
        return 1.0
    m2 = mach * mach
    a = ((gamma + 1.0) * m2 / ((gamma - 1.0) * m2 + 2.0)) ** (gamma / (gamma - 1.0))
    b = ((gamma + 1.0) / (2.0 * gamma * m2 - (gamma - 1.0))) ** (1.0 / (gamma - 1.0))
    return a * b


def bisect(fn, lo, hi, tol=1e-10, it=200):
    flo, fhi = fn(lo), fn(hi)
    if flo == 0.0:
        return lo
    if fhi == 0.0:
        return hi
    if flo * fhi > 0.0:
        raise ValueError(f"no sign change in [{lo}, {hi}]: {flo}, {fhi}")
    for _ in range(it):
        mid = 0.5 * (lo + hi)
        fm = fn(mid)
        if (fm > 0.0) == (fhi > 0.0):
            hi, fhi = mid, fm
        else:
            lo, flo = mid, fm
        if hi - lo < tol * max(1.0, abs(mid)):
            break
    return 0.5 * (lo + hi)


@dataclass
class Inputs:
    """Published engine values and component assumptions (see the input CSV)."""

    airflow: float  # kg/s at sea level static
    bypass: float
    opr: float
    thrust_mil: float  # N, uninstalled sea level static
    thrust_max: float  # N
    e_fan: float
    e_comp: float
    e_turb: float
    pi_burner: float
    eta_burner: float
    eta_mech: float
    pi_mixer: float
    pi_ab: float
    eta_ab: float
    pi_nozzle: float
    pi_inlet: float
    gamma_hot: float
    cp_hot: float
    heating_value: float  # J/kg

    @staticmethod
    def load(*paths: Path) -> "Inputs":
        """Values of the first file, replaced by those of any later file."""
        vals = {}
        for path in paths:
            with open(path, newline="") as f:
                for row in csv.DictReader(r for r in f if not r.startswith("#")):
                    vals[row["key"]] = float(row["value"])
        return Inputs(
            airflow=vals["airflow_lb_s"] * LB,
            bypass=vals["bypass_ratio"],
            opr=vals["overall_pressure_ratio"],
            thrust_mil=vals["thrust_mil_lbf"] * LBF,
            thrust_max=vals["thrust_max_lbf"] * LBF,
            e_fan=vals["e_fan"],
            e_comp=vals["e_compressor"],
            e_turb=vals["e_turbine"],
            pi_burner=vals["pi_burner"],
            eta_burner=vals["eta_burner"],
            eta_mech=vals["eta_mech"],
            pi_mixer=vals["pi_mixer"],
            pi_ab=vals["pi_ab"],
            eta_ab=vals["eta_ab"],
            pi_nozzle=vals["pi_nozzle"],
            pi_inlet=vals["pi_inlet"],
            gamma_hot=vals["gamma_hot"],
            cp_hot=vals["cp_hot"],
            heating_value=vals["heating_value"],
        )


@dataclass
class Point:
    """One solved operating point."""

    thrust: float = 0.0  # N, net, nozzle fully expanded
    fuel: float = 0.0  # kg/s, burner + afterburner
    airflow: float = 0.0  # kg/s
    corrected_airflow: float = 0.0  # kg/s
    bypass: float = 0.0
    pi_fan: float = 0.0
    pi_comp: float = 0.0
    tt4: float = 0.0
    tt45: float = 0.0
    tt5: float = 0.0
    tt6a: float = 0.0
    tt7: float = 0.0
    n1: float = 0.0  # fraction of the design fan speed
    n2: float = 0.0
    nozzle_area: float = 0.0  # throat, m^2
    extra: dict = field(default_factory=dict)


class Engine:
    def __init__(self, inp: Inputs):
        self.i = inp
        self.rt = inp.cp_hot * (inp.gamma_hot - 1.0) / inp.gamma_hot
        self._design()

    # --- component relations -------------------------------------------
    def _fuel_air(self, tt3: float, tt4: float) -> float:
        i = self.i
        return (i.cp_hot * tt4 - CP_C * tt3) / (i.eta_burner * i.heating_value - i.cp_hot * tt4)

    def _design(self):
        i = self.i
        t0, p0 = isa(0.0)
        gc = (GAMMA_C - 1.0) / GAMMA_C
        gt = (i.gamma_hot - 1.0) / i.gamma_hot

        def core(tt4, pi_f):
            tau_f = pi_f ** (gc / i.e_fan)
            tt13 = t0 * tau_f
            pi_c = i.opr / pi_f
            tt3 = tt13 * pi_c ** (gc / i.e_comp)
            f = self._fuel_air(tt3, tt4)
            tt45 = tt4 - CP_C * (tt3 - tt13) / (i.eta_mech * (1.0 + f) * i.cp_hot)
            tt5 = tt45 - (1.0 + i.bypass) * CP_C * (tt13 - t0) / (
                i.eta_mech * (1.0 + f) * i.cp_hot
            )
            if tt5 <= 0.0:
                return None
            tau_th = tt45 / tt4
            tau_tl = tt5 / tt45
            pi_th = tau_th ** (1.0 / (gt * i.e_turb))
            pi_tl = tau_tl ** (1.0 / (gt * i.e_turb))
            return dict(tau_f=tau_f, tt13=tt13, pi_c=pi_c, tt3=tt3, f=f, tt45=tt45, tt5=tt5,
                        tau_th=tau_th, pi_th=pi_th, tau_tl=tau_tl, pi_tl=pi_tl)

        def fan_pr(tt4):
            # Mixer: equal total pressure in both streams, so the pressure
            # ratios from fan exit to turbine exit multiply to one.
            def res(pi_f):
                c = core(tt4, pi_f)
                if c is None:
                    return -1.0
                return c["pi_c"] * i.pi_burner * c["pi_th"] * c["pi_tl"] - 1.0
            return bisect(res, 1.2, 8.0)

        def dry_thrust(tt4):
            pi_f = fan_pr(tt4)
            c = core(tt4, pi_f)
            pt = self._exhaust(c, pi_f, i.bypass, t0, p0 * i.pi_inlet, p0, 0.0, i.airflow / (1 + i.bypass), None)
            return pt.thrust

        self.tt4_max = bisect(lambda t: dry_thrust(t) - i.thrust_mil, 1200.0, 2300.0)
        pi_f = fan_pr(self.tt4_max)
        c = core(self.tt4_max, pi_f)
        self.pi_f_design = pi_f
        self.tau_th = c["tau_th"]
        self.pi_th = c["pi_th"]
        m_core = i.airflow / (1.0 + i.bypass)
        pt4 = p0 * i.pi_inlet * i.opr * i.pi_burner
        self.k4 = m_core * math.sqrt(self.tt4_max) / pt4
        self.mix_c = i.bypass / ((1.0 + c["f"]) * math.sqrt(c["tt5"] / c["tt13"]))
        self.fan_work_design = t0 * (c["tau_f"] - 1.0)
        self.comp_work_design = c["tt3"] - c["tt13"]

        def wet_thrust(tt7):
            return self._exhaust(c, pi_f, i.bypass, t0, p0 * i.pi_inlet, p0, 0.0, m_core, tt7).thrust

        self.tt7_max = bisect(lambda t: wet_thrust(t) - i.thrust_max, 1000.0, 2600.0)
        self.design_dry = self._exhaust(c, pi_f, i.bypass, t0, p0 * i.pi_inlet, p0, 0.0, m_core, None)
        self.design_wet = self._exhaust(c, pi_f, i.bypass, t0, p0 * i.pi_inlet, p0, 0.0, m_core, self.tt7_max)
        self.w2c_design = i.airflow / i.pi_inlet  # corrected to the fan face

    def _exhaust(self, c, pi_f, alpha, tt2, pt2, p0, v0, m_core, tt7):
        """Mixer, afterburner and nozzle. tt7 None = afterburner off."""
        i = self.i
        f = c["f"]
        m6 = 1.0 + f
        cp6a = (m6 * i.cp_hot + alpha * CP_C) / (m6 + alpha)
        r6a = (m6 * self.rt + alpha * R_AIR) / (m6 + alpha)
        tt6a = (m6 * i.cp_hot * c["tt5"] + alpha * CP_C * c["tt13"]) / (m6 * i.cp_hot + alpha * CP_C)
        pt6a = pt2 * pi_f * i.pi_mixer  # pt16 = pt5 = pt2 * pi_f
        f_ab = 0.0
        if tt7 is None:
            tt9, cp9, r9 = tt6a, cp6a, r6a
            # Afterburner off: half the lit pressure loss (flame holders only).
            pt9 = pt6a * (1.0 - 0.5 * (1.0 - i.pi_ab)) * i.pi_nozzle
        else:
            # Energy balance per unit core air: (m6 + alpha) gas at tt6a plus
            # afterburner fuel to tt7, burned gas at cp_hot.
            f_ab = ((m6 + alpha) * (i.cp_hot * tt7 - cp6a * tt6a)) / (
                i.eta_ab * i.heating_value - i.cp_hot * tt7
            )
            tt9, cp9, r9 = tt7, i.cp_hot, self.rt
            pt9 = pt6a * i.pi_ab * i.pi_nozzle
        g9 = cp9 / (cp9 - r9)
        npr = max(pt9 / p0, 1.0)
        v9 = math.sqrt(2.0 * cp9 * tt9 * (1.0 - npr ** (-(g9 - 1.0) / g9)))
        m9 = m_core * (m6 + alpha + f_ab)
        m0 = m_core * (1.0 + alpha)
        # Throat area for the flow at Mach 1 (if the nozzle is choked).
        mfp = math.sqrt(g9 / r9) * (2.0 / (g9 + 1.0)) ** ((g9 + 1.0) / (2.0 * (g9 - 1.0)))
        area = m9 * math.sqrt(tt9) / (pt9 / i.pi_nozzle * mfp)
        p = Point()
        p.thrust = m9 * v9 - m0 * v0
        p.fuel = m_core * (f + f_ab)
        p.airflow = m0
        p.bypass = alpha
        p.pi_fan = pi_f
        p.pi_comp = c["pi_c"]
        p.tt45 = c["tt45"]
        p.tt5 = c["tt5"]
        p.tt6a = tt6a
        p.tt7 = tt9
        p.nozzle_area = area
        p.extra = dict(npr=npr, v9=v9, f=f, f_ab=f_ab)
        return p

    # --- off design ------------------------------------------------------
    def _off_core(self, tt2: float, tt4: float):
        """Core state at a fan-face temperature and turbine inlet temperature.

        Assumptions: both turbine nozzles choked (constant high-pressure
        turbine temperature ratio), equal total pressure in the two streams
        at the mixer, mixer entry Mach numbers as at design (flow split
        follows the square root of the temperature ratio)."""
        i = self.i
        gc = (GAMMA_C - 1.0) / GAMMA_C
        gt = (i.gamma_hot - 1.0) / i.gamma_hot

        def state(tau_f):
            tt13 = tt2 * tau_f
            pi_f = tau_f ** (i.e_fan / gc)
            f = 0.02
            for _ in range(30):
                tt3 = tt13 + i.eta_mech * (1.0 + f) * i.cp_hot * tt4 * (1.0 - self.tau_th) / CP_C
                f_new = self._fuel_air(tt3, tt4)
                if abs(f_new - f) < 1e-13:
                    break
                f = f_new
            pi_c = (tt3 / tt13) ** (i.e_comp / gc)
            pi_tl = 1.0 / (pi_c * i.pi_burner * self.pi_th)
            if pi_tl >= 1.0:
                return None
            tau_tl = pi_tl ** (gt * i.e_turb)
            tt45 = tt4 * self.tau_th
            tt5 = tt45 * tau_tl
            alpha = self.mix_c * (1.0 + f) * math.sqrt(tt5 / tt13)
            res = (1.0 + alpha) * CP_C * tt2 * (tau_f - 1.0) - i.eta_mech * (1.0 + f) * i.cp_hot * (tt45 - tt5)
            return dict(tau_f=tau_f, tt13=tt13, pi_f=pi_f, pi_c=pi_c, tt3=tt3, f=f, tt45=tt45,
                        tt5=tt5, alpha=alpha, res=res)

        def res(tau_f):
            s = state(tau_f)
            return 1.0 if s is None else s["res"]

        # The residual rises with the fan temperature ratio.
        lo, hi = 1.0005, 2.2
        tau_f = bisect(res, lo, hi)
        return state(tau_f)

    def _run(self, mach, t0, p0, tt4, wet: bool):
        i = self.i
        tau_r = 1.0 + 0.5 * (GAMMA_C - 1.0) * mach * mach
        tt2 = t0 * tau_r
        pt2 = p0 * tau_r ** (GAMMA_C / (GAMMA_C - 1.0)) * i.pi_inlet * normal_shock_recovery(mach)
        s = self._off_core(tt2, tt4)
        pt4 = pt2 * s["pi_f"] * s["pi_c"] * i.pi_burner
        m_core = self.k4 * pt4 / math.sqrt(tt4)
        v0 = mach * math.sqrt(GAMMA_C * R_AIR * t0)
        pt = self._exhaust(s, s["pi_f"], s["alpha"], tt2, pt2, p0, v0, m_core,
                           self.tt7_max if wet else None)
        pt.tt4 = tt4
        pt.corrected_airflow = pt.airflow * math.sqrt(tt2 / 288.15) / (pt2 / 101325.0)
        pt.n1 = math.sqrt(tt2 * (s["tau_f"] - 1.0) / self.fan_work_design)
        pt.n2 = math.sqrt((s["tt3"] - s["tt13"]) / self.comp_work_design)
        pt.extra["tt3"] = s["tt3"]
        pt.extra["tt2"] = tt2
        return pt

    def full_power_tt4(self, mach, t0, p0) -> float:
        """Control: the turbine inlet temperature limit, or less where the fan
        would pass more than its design corrected airflow (cold inlet air)."""
        def over(tt4):
            return self._run(mach, t0, p0, tt4, False).corrected_airflow - self.w2c_design
        if over(self.tt4_max) <= 0.0:
            return self.tt4_max
        return bisect(over, 0.45 * self.tt4_max, self.tt4_max, tol=1e-9)

    def point(self, mach, altitude, wet: bool, d_temp: float = 0.0, tt4: float | None = None) -> Point:
        t0, p0 = isa(geopotential(altitude), d_temp)
        if tt4 is None:
            tt4 = self.full_power_tt4(mach, t0, p0)
        return self._run(mach, t0, p0, tt4, wet)

    def corrected(self, mach, theta, wet: bool) -> Point:
        """Full power at air temperature theta x 288.15 K and sea level
        pressure. Thrust, fuel flow and airflow at another pressure are these
        values times the pressure ratio: with no Reynolds number effects in
        the model, the engine runs at the same corrected point."""
        t0, p0 = theta * 288.15, 101325.0
        return self._run(mach, t0, p0, self.full_power_tt4(mach, t0, p0), wet)
