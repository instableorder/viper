# fm_tables: flight-model data from NASA TP-1538

The low-speed F-16 aerodynamic data in `data/fm/tp1538/` comes from
NASA TP-1538 (Nguyen et al., 1979), a US Government work:
https://ntrs.nasa.gov/citations/19800005879. The NTRS scan is an image of a
computer printout, so the tables are transcribed here with two independent
readings of every value, and every value in the output carries its printed
page and how it was confirmed.

Inputs: the NTRS PDF (not in the repo). `tp1538_pages.json` maps each PDF
page (printed page + 6) to its rotation, layout and table ids.

## Status of a value

| status   | meaning |
|----------|---------|
| `A=B`    | Pass A (machine) and pass B (visual) read the same number. |
| `review` | They differed; decided from the zoomed cell image, see `review/pNNN.txt`. |
| `B=B2`   | Short hand-set columns (`.019`, `.0007`): two independent visual readings agree. |
| `SI=US`  | Tables I and VI: the SI and US printings agree after unit conversion. |
| `B=text` | Table I: visual reading equals the PDF text layer. |
| `estimated` | Not from a published table (later Mach and engine data); needs a `basis` column. |

`tools/ci/check_fm_provenance.py data/fm` runs in CI and fails on any value
without a page and a known status.

## Passes

* **Pass A** (`transcribe.py passA`): render at 300 dpi, deskew, remove ruled
  guide lines, find number boxes, cut each into sign, point and digit glyphs
  on the printer's fixed pitch, and classify digits with a nearest-neighbour
  model trained on glyphs from this scan (`glyphs.npz`). Low-margin digits and
  layout problems are flagged in `passes/A/pNNN.flags.json`.
* **Pass B** (`passes/B/pNNN.txt`): the page images read and typed by eye.
  Alpha-beta pages keep the printed row layout (two rows per alpha); list
  pages have one line per table, in page order.
* **Pass B2** (`passes/B2/pNNN.txt`): a second visual reading of the short
  columns that pass A does not read.

## Workflow for a page

    python3 transcribe.py passA     --pdf TP1538.pdf 51
    python3 transcribe.py crops     --pdf TP1538.pdf 51   # images of disagreements
    python3 accept.py 51 B 3,4 9,6=.10650                  # record decisions
    python3 transcribe.py reconcile --pdf TP1538.pdf 51   # refuses while cells are open
    python3 checks.py                                     # symmetry and spike checks
    python3 tables_i_vi.py                                # Tables I and VI

`checks.py` tests beta symmetry (CX, CZ, Cm even; CY, Cn, Cl odd) and flags
spikes against neighbours. Remaining flags are at alpha >= 30 deg, where the
wind-tunnel data really is irregular; both passes agree on those cells.

Dependencies: `pip install -r requirements.txt` plus `pdftoppm` (poppler).

## Check against an independent transcription

`compare_mat.py` compares `data/fm/tp1538/` with the MATLAB data of
https://github.com/selahattinzava/F16-Dynamic-Modelling (MIT), typed from the
same report by someone else. It only reads that copy and prints differences;
nothing is taken from it. Run by hand (needs scipy):

    python3 compare_mat.py ../../data/fm/tp1538 /path/to/F16-Dynamic-Modelling

Result on 2026-12-17: 13,690 values compared (all of Table III that both hold,
and the three thrust tables of Table VI).

* Six lateral control tables (`CY_da20`, `CY_da20_lef`, `CY_dr30`, `CL_da20`,
  `CL_da20_lef`, `CL_dr30`) differ in the other copy by one constant per alpha
  row. That is a different definition of the table there, not a reading
  difference; our values are the printed ones.
* 53 single values differ:
  * 19 are the alpha 30 row of `CL_da20_lef`: the same constant offset in 18
    cells, and the beta 0 cell, which reads -.0229 on the page image as here.
  * 13 are plainly typing slips in the other copy (a shifted decimal point or
    a fifth digit that the printout does not have).
  * 21 were looked up on the page images. 19 read as in Viper. Two cells with
    a ruled guide line through a digit stay uncertain and keep status
    `review`: `CX_dh25` at alpha 0, beta 15 (-.0986 here, -.0984 there) and
    `CL_dhm25` at alpha 30, beta 25 (-.0428 here, -.0628 there; the mirrored
    cell at beta -25 reads .0429, which supports -.0428).
* No value in `data/fm/tp1538/` was changed.

## Curves read from figures (`figures.py`)

Wind tunnel curves that exist only as plots (NASA CR-3053 volume 2 and
TP-3355, in `data/fm/cr3053/` and `data/fm/tp3355/`) are read by
`figures.py`. `figures.json` holds one entry per plot panel: PDF and page,
the pixel positions of labelled grid lines, the plot area and the marker
method. Every value gets status `figure` and its PDF page.

    python3 tools/fm_tables/figures.py --pdf-dir <folder with the NTRS PDFs> --check

`--write` rewrites the CSVs, `--check` fails if a re-reading differs from the
files in the repository or a panel yields another number of points than
recorded. It needs `pdfimages` (poppler) and the PDFs under the names in
`figures.json`, so it is run by hand and not in CI. `viper_fm_tunnel_report`
(ctest `fm_tunnel_report`) prints the aerodynamic model next to these curves.

## Mach tables (`mach_tables.py`)

`mach_tables.py data/fm` derives the Mach tables of the aerodynamic model
(`data/fm/estimated/mach_lift_ratio.csv`, `mach_alpha0.csv`, `mach_xac.csv`)
from the digitized curves: ratios and differences between the newer tunnel
data's own low-speed curve and its Mach 0.9, 1.2 and 1.6 curves, never an
absolute value (DR-45; the reason is in the tool's header). `--check` runs in
CI and fails if the tables differ from a fresh run.
