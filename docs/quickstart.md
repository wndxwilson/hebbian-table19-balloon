---
icon: lucide/rocket
---

# Quickstart

## 1. Prepare the new machine

| Computer | Needs | Status |
| --- | --- | --- |
| Linux x86-64 | Ubuntu 24.04 or newer | tested |
| Mac with Apple Silicon | macOS 14 or newer, and `xcode-select --install` once | local simulator used on Mac |

Install Git and [Pixi](https://pixi.sh). Open a new terminal and check that `pixi --version` works.
Use `--no-openai` for local planning without an API key.

## 2. Set up the demos

```bash
git clone https://github.com/wndxwilson/hebbian-table19-balloon.git
cd hebbian-table19-balloon
pixi run --locked setup
```

If you already cloned the repo, run `git pull --ff-only` inside it, then `pixi run --locked setup`.
Pixi uses `pixi.lock` to install the runtime and build tools. Setup downloads the SO-101 model,
then builds the pinned RUA server and camera program. The first build can take several minutes.

Keep `.pixi/`, `third_party/`, `out/` and `.env` on each machine. Setup recreates the environments
and build files locally. You can rerun it after an interrupted download.

## 3. Run

| Command | What you get |
| --- | --- |
| `pixi run normal` | OpenAI controls the wall demo with a healthy gripper |
| `pixi run failed` | same agent, with the configured motor locked at startup |
| `pixi run viewer` | [Cameras](http://127.0.0.1:8191/cameras) and the 3D arm viewer with joint sliders |
| `pixi run sim` | the cup demo, control page at <http://127.0.0.1:8800> |
| `pixi run trial --seed 1 --knock` | one scored cup build |
| `pixi run serve` | this site, with live reload |

On a desktop, `normal`, `failed`, `sim` and `trial` open the MuJoCo window by default.
Close the window after a run to exit. For an offscreen run, add `--no-viewer` or `--no-mujoco`,
for example `pixi run failed --no-viewer`. Both flags keep the physics running.
See the [wall setup](wall.md) for configuration and recording.

## Keys

Put them in a file called `.env`. Git ignores it and Pixi loads it on every run.
Set the wall demo model in `config.toml`.

```bash
OPENAI_API_KEY=...
TYPESAFE_API_KEY=...   # optional: Jev, cup demo only
```

!!! warning "Keep Python at 3.14"
    `hebbian-rua` 0.3.0 crashes on import with Python 3.12 and 3.13.
