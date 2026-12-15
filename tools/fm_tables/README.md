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
