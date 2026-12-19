# NASA TP-3355: F-16C supersonic wind tunnel curves

Marker readings from NASA TP-3355 (Fox and Forrest, "Supersonic Aerodynamic
Characteristics of an Advanced F-16 Derivative Aircraft Configuration", 1993),
a US Government work: https://ntrs.nasa.gov/citations/19930022544. The report
compares a derivative wing with a 1/15-scale F-16C model tested alongside it
in the Langley Unitary Plan Wind Tunnel. Only the F-16C curves (circle
symbols) are kept.

| file | figure, PDF page | content |
|------|------------------|---------|
| `fig30_lift.csv`, `fig30_cm.csv` | 30, 99 | CL against angle of attack, Cm against CL, Mach 1.60 |
| `fig30_drag.csv` | 30 concluded, 100 | CD against CL, Mach 1.60 |
| `fig31_cla.csv`, `fig31_cdmin.csv`, `fig31_ldmax.csv` | 31, 101 | lift-curve slope, minimum drag and best lift-to-drag ratio at Mach 1.60, 1.80, 2.00 and 2.16 |

Configuration: tip missiles (the report names the missile; Viper does not
repeat real weapon names — see data/fm/stores/README.md), leading-edge flap
-2 deg and trailing-edge flap -2 deg (the report calls this the standard
supersonic setting),
stabilator 0, reference area 300 ft2 full scale, moments about 0.35 c.

## How the values were read

`tools/fm_tables/figures.py` finds the hollow symbols and converts their
centres with the grid lines listed in `tools/fm_tables/figures.json`.

* The scanned pages are rotated by about 0.5 deg; the grid lines were measured
  inside each plot and the rotation is corrected.
* Where the F-16C curve and the report's other configuration share a plot, a
  rough guide curve in `figures.json` selects the F-16C symbols. It does not
  change a value. Symbols hidden under the other configuration's symbols are
  missing; nothing is interpolated.
* Reading accuracy is about 0.05 deg, 0.005 in CL, 0.001 in Cm and 0.001 in
  CD. The angles of the lift curve come out a steady 0.06 deg below round
  values, which is inside that accuracy.

These files are comparison data (`tests/fm/validation/tunnel.csv`). The flight
model does not read them yet.
