# PythonDottedPointCloudWalkTerminal

**Web version:** https://pointcloudwalk.three.sudarshantechlabs.com

![License: MIT](https://img.shields.io/badge/license-MIT-green) ![Python 3](https://img.shields.io/badge/python-3-blue) ![Terminal](https://img.shields.io/badge/platform-terminal-black)

> A walk down a forest path that looks 3D-scanned, drawn as grey-white and green dots in your terminal, where the far end of the path twists into a vortex and lets go.

PythonDottedPointCloudWalkTerminal is a single Python script that turns a terminal into a point-cloud scan of a forest track. The camera walks the path, the world ahead winds into a spiral and unwinds, then the view cuts to a tunnel with light at the end and a raised view from the verge. Every cell is a 24-bit coloured character. It is the terminal twin of the ThreeJSDottedPointCloudWalk three.js page and needs nothing beyond the Python standard library.

## Screenshots

![PythonDottedPointCloudWalkTerminal screenshot 1](screenshots/screenshot-1.jpg)
![PythonDottedPointCloudWalkTerminal screenshot 2](screenshots/screenshot-2.jpg)
![PythonDottedPointCloudWalkTerminal screenshot 3](screenshots/screenshot-3.jpg)
![PythonDottedPointCloudWalkTerminal screenshot 4](screenshots/screenshot-4.jpg)

## Overview

The forest comes from the same seeded generator as the three.js page, so both show the same trees, bushes and path; the terminal version only scatters fewer points over it (about 53,000 instead of 3 million). Each frame projects the points near the camera into the character grid, adds up their brightness per cell and picks a character from ` .·:•*` by how dense the cell is; the colour comes from the nearest point. Scan rays are drawn as short lines and stars sit at infinity. The vortex twists every point around the line from the camera to a spot 30 m ahead, more the further away it is, so the ground at your feet stays still. One loop takes 22 seconds: walk 13 s, tunnel 4.5 s, verge 4.5 s. A readout on the top row shows the shot, the time, the twist and how many points were drawn; the keys are on the bottom row.

## Features

- A seeded forest shared with the three.js twin: `build_layout()` uses `mulberry32(1337)` and yields the same 2430 tubes and 2460 clumps, so both versions show the same trees, bushes and path.
- About 53,000 points scattered over that layout at the default `--density 0.016`, using stochastic rounding so a sparse density stays unbiased.
- Each cell accumulates the brightness of nearby points and picks a character from the ramp ` .·:•*` by density, taking its colour from the nearest point.
- A 22-second loop of three shots — walk 13 s, tunnel 4.5 s, verge 4.5 s — with every cut happening untwisted.
- A vortex that twists each point around the line to a spot 30 m ahead, fading in from 2.5 m to 20 m deep so the ground at your feet never moves.
- Scan rays drawn as short lines, and stars sitting at infinity.
- A readout on the top row showing the shot, the time, the twist and the points drawn, with the keys on the bottom row.
- A snapshot mode (`--at`) with settable `--cols` and `--rows`, plus an off-screen benchmark mode.

## Usage

```sh
git clone https://github.com/SUDARSHANCHAUDHARI/PythonDottedPointCloudWalkTerminal.git
cd PythonDottedPointCloudWalkTerminal
```

```sh
python3 pointcloud_walk.py                                # run full-screen
python3 pointcloud_walk.py --at 8                         # print one frame at t = 8 s and exit
python3 pointcloud_walk.py --at 8 --cols 120 --rows 40    # same, on a 120 x 40 grid
python3 pointcloud_walk.py --bench 120                    # time 120 frames across one loop, print the stats
```

The full-screen mode follows the terminal size and aims for 30 frames per second. A `--at` snapshot prints the rows with colour codes, so it can be piped or saved to a file.

## Keys

| Key | Action |
| --- | --- |
| `Space` | Pause or resume |
| `R` | Restart the 22-second loop |
| `Q` | Quit (`Ctrl+C` works too) |

## Options

| Option | Meaning |
| --- | --- |
| `--at T` | Print one frame at time `T` seconds and exit |
| `--cols N` | Grid width (default: the terminal width) |
| `--rows N` | Grid height (default: the terminal height) |
| `--bench N` | Render `N` frames across one loop off-screen (120 x 40 unless set) and print the time per frame |
| `--density D` | Points per layout unit (default 0.016); higher is denser and slower |

## Requirements

- Python 3, standard library only. No `pip install`.
- A terminal with 24-bit (truecolor) support, such as iTerm2, kitty, WezTerm, GNOME Terminal or Windows Terminal.
- The full-screen mode needs a POSIX terminal (macOS or Linux). Elsewhere, or when the input is not a terminal, use `--at` for a snapshot.

## How It Works

The forest generator is ported 1:1 from the three.js twin — `mulberry32`, `hash3`, `noise3`, `fbm`, `smooth`, the path functions and `ground_h` — so both show the same scene and the page's `checks/layout-check.mjs` holds answers recorded from this file. `scatter()` seeds separately with `mulberry32(9001)`. Each frame projects the points near the camera into the character grid, sums their brightness per cell and picks a glyph from ` .·:•*`; the colour comes from the nearest point. A terminal cell counts as twice as tall as it is wide (`fx = fy * 2`). The vortex is the page's GLSL `swirl()`, so a twist of 0 changes nothing and the cuts stay still.

## Tech Stack

- **Language**: Python 3, standard library only — no `pip install`, no `requirements.txt`
- **Rendering**: 24-bit ANSI escape codes, a z-buffer, and a character chosen from accumulated per-cell density
- **Input**: `termios` and `tty` for cbreak-mode keys; `signal` handling so `SIGTERM` and `SIGHUP` still restore the terminal
- **Maths**: `mulberry32`, value noise, fbm and the `swirl()` twist, all ported from the three.js twin
- **Build**: none

## License

MIT © 2026 Sudarshan Kishor Chaudhari (SudarshanTechLabs) — see [LICENSE](LICENSE).

---

## About

I'm Sudarshan Kishor Chaudhari, a Senior Quality Engineer, Test Automation specialist, and AI systems builder based in Bangkok, Thailand.

I have 13+ years of experience in software quality engineering, working across SaaS, fintech, gaming, web, mobile, cloud, and digital signage platforms. My background combines hands-on test automation with QA leadership, test strategy, CI/CD, release quality, production investigation, and cross-platform validation.

Alongside my professional QA career, I run [SudarshanTechLabs](https://sudarshantechlabs.com/), my independent engineering and product lab where I design, build, test, and ship software across Android, web, AI, cybersecurity, developer tooling, and cross-platform applications.

### What I work on

- ⚙️ **Quality Engineering & Test Automation** — Playwright, Selenium, Cypress, Appium, API testing, automation frameworks, end-to-end testing, CI/CD, release gates, GitHub Actions, risk-based testing, and production validation
- 🤖 **AI Systems & Automation** — AI agents, multi-agent orchestration, MCP servers, AI-assisted QA, prompt tooling, developer workflows, automation systems, and Claude Code plugins
- 📱 **Mobile & Cross-Platform Applications** — Android applications built with Kotlin and Jetpack Compose, Google Play releases, automated build and publishing pipelines, and cross-platform development spanning iOS, web, Windows, and macOS
- 🌐 **Web Applications & Platforms** — Full-stack applications using Next.js, TypeScript, Firebase, Cloudflare, REST APIs, and modern web infrastructure
- 🛠️ **Developer Tooling & CLI Engineering** — Rust, Python, TypeScript, CLI utilities, multi-repository tooling, build automation, release tooling, and engineering productivity systems
- 🛡️ **Cybersecurity & Observability** — Threat detection, log analysis, security auditing, vulnerability assessment, monitoring, and security-focused developer tools
- 📺 **Digital Signage & Device Platforms** — Content validation, playback testing, device compatibility, production investigation, monitoring, and QA across diverse hardware and operating-system environments

My work sits at the intersection of quality engineering, automation, AI, and software development. I approach products with a QA mindset from the beginning: understanding failure modes, designing for testability, automating repetitive work, and building release confidence into the engineering process.

Through SudarshanTechLabs, I also build products and tools from idea to production, covering architecture, development, testing, CI/CD, release automation, monitoring, and ongoing maintenance.

🌐 [sudarshantechlabs.com](https://sudarshantechlabs.com/) · 💼 [LinkedIn](https://linkedin.com/in/sudarshan-chaudhari) · 🐙 [GitHub](https://github.com/SUDARSHANCHAUDHARI) · ✉️ [sunny.sudarshan@gmail.com](mailto:sunny.sudarshan@gmail.com)
