# PythonDottedPointCloudWalkTerminal Repository Instructions

## Scope

PythonDottedPointCloudWalkTerminal is a single Python script, `pointcloud_walk.py`, that draws the point-cloud forest walk in a terminal with 24-bit ANSI colour. It uses only the Python 3 standard library and has no build step. It is the terminal twin of the three.js page in `ThreeJS/ThreeJSDottedPointCloudWalk/index.html`. Do not add third-party packages, a `requirements.txt`, a packaging setup or a curses dependency unless the project owner explicitly asks.

## Behavior contracts

- The forest is seeded and shared with the three.js page: `build_layout()` uses `mulberry32(1337)` and must give the same 2430 tubes, 2460 clumps and 33283 sub-clumps as the page's `buildLayout()`. `mulberry32`, `hash3`, `noise3`, `fbm`, `smooth`, the path functions and `ground_h` are ported 1:1 from the page; change both files together. The page's `checks/layout-check.mjs` holds known answers recorded from this file; re-record them when the layout changes on purpose.
- `scatter()` uses `mulberry32(9001)` and stochastic rounding, so a sparse density stays unbiased. The default `--density 0.016` gives 52,770 points.
- `shot_at(t)` is the page's `shotAt`: a 22 s loop of walk 13 s, tunnel 4.5 s and verge 4.5 s. In the walk the twist is 0 until 2.5 s, 6.2 from 7.5 to 9.6 s and 0 again from 12.7 s, so every cut happens untwisted.
- The swirl in `Renderer.frame` is the page's GLSL `swirl()`: the twist fades in from 2.5 m to 20 m deep, so the ground at the walker's feet never moves, and twist 0 changes nothing.
- A terminal cell counts as twice as tall as it is wide (`fx = fy * 2`). The colours stay grey-white and green on black.
- `--at T` prints one frame to stdout (`--rows` lines with colour codes, the readout on the top row) and exits 0. `--cols` and `--rows` set the grid; the default is the terminal size. `--bench N` renders `N` frames across one loop off-screen and prints the timing.
- The full-screen mode needs an interactive POSIX terminal. Without one it prints `interactive mode needs a terminal; use --at T for a snapshot` and exits 2 instead of a traceback.
- `Space` pauses, `R` restarts, `Q` quits. On any exit, including `Ctrl+C`, `SIGTERM` and `SIGHUP`, the terminal is restored: colours reset, cursor shown, alternate screen left, and the saved terminal mode put back.
- Keep the current look. Change it only when asked, one part at a time.

## Verification

Byte-compile the script and render snapshots before committing:

```sh
python3 -m py_compile pointcloud_walk.py
python3 pointcloud_walk.py --at 8 --cols 100 --rows 30 > /tmp/dottedpointcloudwalk-at8.txt   # exit 0, 30 rows; top row: POINTCLOUD WALK  WALK  t   8.0s  twist 6.20
python3 pointcloud_walk.py --at 15 --cols 100 --rows 30 > /dev/null                          # exit 0; the tunnel shot
python3 -B -c "import pointcloud_walk as p; t, b = p.build_layout(); print(len(t), len(b))"   # 2430 2460, the same as the three.js page
```

`py_compile` writes `__pycache__/`, which Git ignores. Look at the snapshot with `cat /tmp/dottedpointcloudwalk-at8.txt` in a truecolor terminal. The interactive mode (keys, resize, terminal restore) does not show up in these checks; ask the owner to run `python3 pointcloud_walk.py` and confirm it.

## Repository safety

- Use `SUDARSHANCHAUDHARI <sunny.sudarshan@gmail.com>` for Git operations.
- Stage files explicitly; do not use `git add .`.
- Never commit `.env*`, credentials, private keys, host-local state, or generated caches.
- This repository is **public**: the project owner approved public visibility on 2026-12-04. Everything committed here is world-readable, so never add anything that should not be.
- Do not add GitHub Actions workflows.
