---
icon: lucide/rocket
---

# Quickstart

## 1. Prepare the new machine

| Computer | Needs | Status |
| --- | --- | --- |
| Linux x86-64 | Ubuntu 24.04 or newer | tested |
| Mac with Apple Silicon | macOS 14 or newer, and `xcode-select --install` once | **not yet run on a Mac** |

Install Git and [Pixi](https://pixi.sh). Open a new terminal and check that `pixi --version` works.
The simulator runs locally without a physical arm, a Cloud login or API keys.

## 2. Set up the demos

```bash
git clone https://github.com/wndxwilson/hebbian-table19-balloon.git
cd hebbian-table19-balloon
pixi run --locked setup
```

If you already cloned the repo, run `git pull --ff-only` inside it, then `pixi run --locked setup`.
Pixi uses `pixi.lock` to install the runtime and build tools. Setup downloads the SO-101 model,
builds the pinned RUA server and camera program, then runs the unit tests.
The first build can take several minutes. Wait for the tests to pass.

Keep `.pixi/`, `third_party/`, `out/` and `.env` on each machine. Setup recreates the environments
and build files locally. You can rerun it after an interrupted download.

## 3. Run

| Command | What you get |
| --- | --- |
| `pixi run blocks` | watch the arm move the red block over the black wall from left to right in MuJoCo |
| `pixi run blocks --block green4 --arms 2` | picks one of 18 blocks with two arms |
| `pixi run wall` | lifts a block over the wall |
| `pixi run wall --break-at lift` | the gripper motor dies during the lift; the arm is not told |
| `pixi run sim` | the cup demo, control page at <http://127.0.0.1:8800> |
| `pixi run trial --seed 1 --knock` | one scored cup build |
| `pixi run test` | unit tests |
| `pixi run serve` | this site, with live reload |

On a desktop, `pixi run blocks` keeps the final view open until you close the window. Use
`pixi run blocks --no-viewer` for an offscreen run. Look for `RESULT GOOD` in the terminal.
Compare the starting view in `out/blocks.png` with the result in `out/blocks_final.png`.

## Optional keys

Put them in a file called `.env`. Git ignores it and pixi loads it on every run. Model names are in `pixi.toml`.

```bash
OPENAI_API_KEY=...
TYPESAFE_API_KEY=...   # optional: Jev, cup demo only
```

!!! warning "Keep Python at 3.14"
    `hebbian-rua` 0.3.0 crashes on import with Python 3.12 and 3.13.
