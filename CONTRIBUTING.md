# Contributing to Viper

## Source rule: original work only

Viper is built only from original work and public sources.

* **Never** copy code, data, tables, textures, models, sounds or manual text
  from Falcon BMS, DCS or any other closed simulator, including leaked or
  "abandonware" material. Do not transcribe values from their files or
  documentation either. Using them as a *feel* benchmark while flying is fine.
* Aircraft data comes from public documents (for example NASA technical
  reports, US Government works) and every value records where it came from:
  report, table or figure, page.
* Avionics and radar behaviour come from public-domain and open literature
  only. Do not contribute material that is classified, export-controlled or
  under NDA.
* Every file under `data/` needs a row in `data/LICENSES.md`; CI checks this.

## Code rules

* C++20, built with Clang (Linux) or clang-cl (Windows). GCC builds are a
  secondary check only.
* Follow DR-02: no wall-clock reads in sim code, no `std::unordered_*` in sim
  state, one seeded PCG stream per random consumer, no compiler flags or
  pragmas that relax floating-point rules.
* Format with `clang-format` (config in the repository root), of the major
  version in `tools/ci/clang-format.txt`: others format some code differently.
  CI runs `clang-format --dry-run --Werror` and `clang-tidy`.
* Any change that alters sim results on purpose re-records the determinism
  goldens in the same pull request and says why.

## Licence of contributions

By contributing you agree that your code is licensed under the MIT licence of
this repository, and that data you add is under the licence you list for it
in `data/LICENSES.md`.
