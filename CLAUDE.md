# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

**Odyssey** — an odometry + motion control library for VEX V5 robots, built
on PROS (kernel 4.2.2). Inspired by LemLib and EZ-Template. Distributed as a
PROS template (compiled `odyssey.a` + headers) via GitHub releases and a
depot branch.

- Docs site: https://jonahchang207.github.io/odyssey/ (MkDocs Material, in `docs/`)
- Library source: `include/odyssey/` (headers) + `src/odyssey/` (implementation)
- `src/main.cpp` is the example robot config — excluded from the library archive
- Optional layers: localization (`localization.cpp` service running `mcl.cpp`
  particle filter or `ekf.cpp` Kalman filter on distance sensors) and the
  brain-screen dashboard + auton selector (`dashboard.cpp`, `autonselector.cpp`)
- `include/pros/`, `firmware/`, `common.mk` are the PROS kernel — do not edit

## Commit rules (important)

- Author every commit as **Jonah Chang <jonahchang207@gmail.com>** (set in
  repo-local git config). Never add `Co-Authored-By: Claude` trailers or
  credit Claude anywhere.
- Work on **`dev`**. `main` is protected (ruleset `protect-main`): changes
  land only via pull request. Use `gh pr create --base main --head dev` then
  `gh pr merge --merge`, and merge `main` back into `dev` afterwards.
- Commit prefixes: `feat:`, `fix:`, `docs:`, `tune:` (PID/odometry values),
  `refactor:`, `chore:`.
- `tools/odyssey.ps1` (run as `.\odyssey`) is the team's menu CLI wrapping
  this workflow — keep it working when changing the workflow.

## Building and testing

- **No ARM toolchain on this machine** — the C++ cannot be compiled locally.
  CI (`.github/workflows/build-template.yml`) compiles every push/PR with
  ARM GCC 14.2 (kernel 4.2 needs `gnu++26`, so GCC >= 14). To verify a code
  change compiles: push to `dev`, then
  `gh run watch <id> --exit-status` on the "Build PROS template" run.
- **Host checks** (no ARM toolchain needed):
  - `make -C tests test` runs the hardware-free unit tests (MCL, odometry
    math, EKF, auton selector, dashboard). Run after any C++ change.
  - `clang++ -std=gnu++2c -fsyntax-only -Wall -Wextra -Iinclude <file>` parses
    a library file or `src/main.cpp` against the vendored PROS headers. CI
    never compiles `src/main.cpp` and never links, so this is the only check
    for the example; verify kernel symbols with
    `nm -C --defined-only firmware/libpros.a | grep <name>`.
  - `make -C tests preview` renders the dashboard pixel-exactly to
    `tests/preview/*.bmp`. Look at it after any layout change.
- **Docs**: `python -m mkdocs build --strict --clean` (install mkdocs-material
  in a venv if missing). Always run this before committing docs changes; strict
  mode catches broken links. Pushes to `main` publish the stable site and
  pushes to `dev` the preview at `/odyssey/dev/` (both via `gh-pages`).
- **Releases**: `gh release create vX.Y.Z --target main` (or `.\odyssey release`).
  CI then builds `odyssey@X.Y.Z.zip` from the tag (the tag version is sed-ed
  into the Makefile), attaches it to the release, and force-pushes
  `depot/stable.json` so `pros c add-depot` users get the new version.
  Only a release updates the depot; merging to main alone does not. Bump
  `VERSION:=` in the Makefile on dev before releasing.
- CI pins `pros-cli` dependencies (`sentry-sdk<3`, `setuptools<81`); if
  template packaging breaks, check pros-cli's dependencies first.

## Code conventions

- Units: **inches** and, user-facing, **compass degrees** (0 = +y, clockwise
  positive). Internally odometry stores standard math radians (0 = +x, CCW
  positive); conversion is `theta_compass = 90 - deg(theta_math)`.
- Sign conventions (documented in `docs/explanation/odometry-math.md`):
  vertical tracking wheel offset negative = left of center; horizontal
  offset negative = behind center. Turn functions work in the compass frame
  (positive output = clockwise = left side forward); drive motions work in
  the math frame (positive angular = CCW = right side faster). Keep any new
  motion internally consistent and say which frame it uses.
- One motion at a time, enforced by `motionMutex` +
  `requestMotionStart`/`endMotion`; async motions re-invoke themselves in a
  `pros::Task` with `[=, this]` capture (never `[&]`). `distTraveled` is -1
  when idle — `waitUntil`/`waitUntilDone` depend on that.
- PROS 4 API only (`pros::MotorGroup`, `pros::v5::MotorBrake`, enum classes —
  the C-style enums often don't convert implicitly). PROS headers define
  macros such as `TEXT_SMALL`, `TOUCH_PRESSED`, `DIGITAL_LEFT`; never use those
  names for your own identifiers.
- Keep math hardware-free where possible so it can be host-tested:
  `odommath.cpp` (tracking-wheel arcs), `mcl.cpp`, `ekf.cpp`,
  `autonselector.cpp`, and the dashboard's `framebuffer.cpp` and
  `dashboardview.cpp`. Internal headers live in `src/odyssey/` and are not
  shipped in the template.
- `mcl::OdometryDelta` is the displacement in the robot frame at the START of
  a step: compose it at the starting heading (`mcl::deltaBetween` builds it).
- Brain screen: never call `pros::screen::print` (it leaks on every call and
  treats the text as a printf format). The dashboard renders into
  `dashboard::Framebuffer` and blits with `pros::screen::copy_area`.
  `src/odyssey/dashboardfonts.cpp` is generated by `tools/bdf_to_font.py` from
  the public-domain X11 misc-fixed fonts; don't hand-edit it.
- Doxygen-style comments on public APIs; docs pages in `docs/` must be
  updated alongside API changes (mkdocs.yml `nav` lists every page).

## Environment gotchas

- macOS: zsh treats `path` and `status` as special variables (don't use them
  as shell variable names); mkdocs isn't installed globally (use a venv).
- Windows PowerShell 5.1: `Get-Content -Raw` + `Set-Content` corrupts UTF-8
  (em-dashes, emoji). Use `[System.IO.File]::ReadAllText/WriteAllText` with
  `UTF8Encoding($false)` instead.
- `pros.exe` is pip-installed but not on PATH:
  `$env:LOCALAPPDATA\Packages\PythonSoftwareFoundation.Python.3.12_qbz5n2kfra8p0\LocalCache\local-packages\Python312\Scripts\pros.exe`
- The git history was deliberately rewritten once (2026-06-09) to fix
  authorship — do not "restore" old refs/original backups.
