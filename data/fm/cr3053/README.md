# NASA CR-3053 volume 2: F-16 wind tunnel curves

Marker readings from the data base volume of NASA CR-3053 (CR-158922, Smith,
Ralston and Mann, General Dynamics for NASA Langley, 1979), a public NASA
contractor report: https://ntrs.nasa.gov/citations/19790003895. The volume is
755 pages of plots printed from microfiche.

| file | figure, PDF page | configuration |
|------|------------------|---------------|
| `fig1_52_lift.csv`, `fig1_52_cm.csv` | 1-52(a), 160 | F-16 with the production forebody strake Z120, Mach 0.20, LEF 25, TEF 0, HT 0, moments about 0.35 c |
| `fig3_78_lift.csv`, `fig3_78_cm.csv`, `fig3_78_drag.csv` | 3-78(a) and (c), 572 and 574 | F-16 full-scale-development configuration, strake Z103, Mach 0.90, LEF 0, TEF 0, HT 0, moments about 0.25 c |
| `fig3_82_lift.csv`, `fig3_82_cm.csv`, `fig3_82_drag.csv` | 3-82(a) and (c), 585 and 587 | same, Mach 1.20 |

All coefficients use the 300 ft2 (27.87 m2) reference area.

## How the values were read

`tools/fm_tables/figures.py` finds the plot symbols and converts their centres
with the grid lines listed in `tools/fm_tables/figures.json`. What to know:

* Each figure overplots two or three runs that differ only in a nose or
  forebody strake detail. Their symbols fall on top of each other in the
  range kept here, and a reading is the centre of the overprinted symbols. In
  the Mach 1.20 drag plot the two runs were taken at different angles, so
  both sets of symbols appear as separate rows on one curve.
* Symbols that merged with a neighbour into one blob are left out, so a curve
  can have gaps. Nothing is interpolated.
* Reading accuracy is about 0.1 deg, 0.01 in CL, 0.003 in Cm and 0.001 in CD
  (small-scale drag plots). The page of figure 1-52 is rotated by 0.3 deg in
  the scan, which is corrected.
* Strake Z103 is the 164.0 in strake of the development aircraft; the
  production strake Z120 is 169.5 in. The transonic figures of the production
  strake in this volume are for other flap settings.

These files are comparison data (`tests/fm/validation/tunnel.csv`). The flight
model does not read them yet.
