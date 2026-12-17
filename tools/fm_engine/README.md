# Engine tables (flight model step 3, DR-44)

`make_tables.py` writes the tables of the F110-GE-129 class engine that
`engine/fm` reads at run time:

    data/fm/estimated/f110_thrust_mil.csv   f110_fuel_mil.csv   f110_deck_ratio_mil.csv
    data/fm/estimated/f110_thrust_max.csv   f110_fuel_max.csv   f110_deck_ratio_max.csv

    python3 tools/fm_engine/make_tables.py data/fm            # write
    python3 tools/fm_engine/make_tables.py data/fm --check    # CI: files match
    python3 tools/fm_engine/make_tables.py data/fm --report   # comparison below

Python standard library only. The tables are generated files: change the
inputs or the model and run the tool, never edit them by hand.

## The rule

Nothing here is adjusted to flight results or to a row of
`tests/fm/validation/anchors.csv`. The inputs are published engine values,
typical textbook component values chosen before any comparison, and the NASA
TP-1538 deck. The validation rows judge the result afterwards. If a row
misses, it stays a known gap.

## What the tables are

1. **Cycle model** (`cycle.py`): a mixed-flow afterburning turbofan computed
   station by station (inlet, fan, compressor, burner, two turbines, mixer,
   afterburner, nozzle). Run with F110-GE-129 values
   (`data/fm/estimated/f110_cycle.csv`) and with F100-PW-100 values
   (`f100_cycle.csv` on top of the same component values).
2. **NASA deck**: TP-1538 table VI is the only public thrust deck of an F-16.
   It is for the F100 and covers Mach 0.2 to 1.0, sea level to 15 240 m.
3. **At run time** thrust = F110 model x pressure ratio x (NASA deck / F100
   model). The F110 model is stored in corrected form: thrust and fuel flow
   at sea level pressure against Mach number and air temperature ratio
   (`f110_thrust_*.csv`, `f110_fuel_*.csv`). With no Reynolds number effects
   in the model the engine runs at the same corrected point at any pressure,
   so multiplying by the pressure ratio is exact for the model, and the
   actual air temperature (hot day, cold day) enters directly. The deck /
   F100 model ratio (`f110_deck_ratio_*.csv`) is looked up by Mach number and
   altitude and held at the nearest edge outside the deck (below Mach 0.2,
   above Mach 1, above 15 240 m). Fuel flow takes the same ratio, so fuel per
   unit thrust is the model's.

So the model supplies what no public source gives (the step from F100 to
F110, the supersonic range, fuel flow), and the public deck supplies the
level where it exists, including the installation in the F-16. This replaces
the earlier constant rating ratios (1.168 and 1.233) and the tuned Mach slope
above Mach 1.

## Cycle model

Inputs from public sources: airflow, bypass ratio, overall pressure ratio and
the two sea-level static ratings. Component efficiencies and pressure losses
are typical values for the engine generation (each row of `f110_cycle.csv`
names its source). Two gas models: air (gamma 1.4) up to the burner,
combustion gas (gamma 1.3) after it; the mixed stream uses mass-weighted
properties.

**Design point (sea level static).** Three unknowns are solved, not chosen:

* fan pressure ratio: from equal total pressure of the core and bypass
  streams at the mixer;
* turbine inlet temperature: so that dry thrust equals the published
  military rating at the published airflow;
* afterburner exit temperature: so that thrust equals the published maximum
  rating.

**Other flight conditions.** Assumptions, all stated here and none fitted:

* both turbine nozzles are choked, so the high-pressure turbine keeps its
  temperature ratio and the core flow follows burner pressure over the root
  of turbine inlet temperature;
* the two streams keep equal total pressure at the mixer and their Mach
  numbers there stay as at the design point, so the bypass ratio follows the
  root of the temperature ratio of the two streams;
* the variable nozzle passes the flow and expands it to ambient pressure;
* control: full power holds the design turbine inlet temperature, except
  where the fan would pass more than its design corrected airflow (cold inlet
  air), where the temperature is lowered to hold that airflow. The
  afterburner holds its design exit temperature;
* inlet: pressure recovery 1 below Mach 1 and the normal-shock total pressure
  ratio above it. The F-16 has a fixed pitot inlet, so this is gas dynamics
  with no chosen number.

Left out, and therefore possible reasons for a remaining error: turbine
cooling air, power and bleed extraction, compressor exit temperature and
pressure limits, Reynolds number effects at altitude, spillage and nozzle
drag, real gas properties.

## How good is the method

`--report` runs the model with F100 values against the NASA deck (deck
divided by model, no factor applied):

| | mean | scatter (rms) | range |
|---|---|---|---|
| military power | 0.999 | 0.040 | 0.887 to 1.071 |
| maximum afterburner | 0.991 | 0.078 | 0.832 to 1.191 |

The largest differences are at maximum afterburner at sea level near Mach 1
(deck up to 19 percent above the model) and at 15 240 m at low Mach (deck up
to 17 percent below). These ratios are what step 3 above carries into the
F110 tables.

The model's fuel per unit thrust at sea level static is 0.78 lb/(lbf h) dry
and 1.90 lit for the F110. No public figure exists for the F110-GE-129; the
F100-PW-229, a contemporary engine of the same class, is listed with 0.76 and
1.94.

## Open points

* The component values in `f110_cycle.csv` were entered from memory of the
  cited table and are marked "to be checked against the printed table".
* The model's turbine inlet temperature (about 1 510 K) is a model quantity.
  It is not comparable with the published 1 780 K, because the model has no
  cooling air.
* Hot and cold days: the model loses about 1 percent of full-power thrust
  per kelvin above standard and gains thrust in cold air only where the fan
  is below its design corrected airflow. This follows from the control
  assumption (design turbine inlet temperature at sea level static on a
  standard day). Real engines are often rated flat over some temperature
  range; no public number exists for the F110, so the hot-day loss may be
  overstated near sea level. The tables cover 202 K to 328 K air temperature
  and hold the edge value outside.
* Outputs for the gauges (speeds, nozzle, temperature) and part power from
  the model are not done: the model computes them (`cycle.Point`), but idle
  and the part-power schedule need a definition first.
