---
icon: lucide/rocket
---

# Quickstart

## 1. Install

Install [pixi](https://pixi.sh). It puts everything else inside this folder.

| Computer | Needs | Status |
| --- | --- | --- |
| Linux x86-64 | Ubuntu 24.04 or newer | tested |
| Mac with Apple Silicon | macOS 14 or newer, and `xcode-select --install` once | **not yet run on a Mac** |

```bash
git clone git@github.com:wndxwilson/hebbian-table19-balloon.git
cd hebbian-table19-balloon
```

## 2. Build the robot server

Once, about 5 minutes:

```bash
pixi run build-rua
```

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
`pixi run blocks --no-viewer` for an offscreen run. The wall transfer saves `out/blocks.png` and
`out/blocks_final.png`.

## Keys

Put them in a file called `.env`. Git ignores it and pixi loads it on every run. Model names are in `pixi.toml`.

```bash
OPENAI_API_KEY=...
TYPESAFE_API_KEY=...   # optional: Jev, cup demo only
```

!!! warning "Keep Python at 3.14"
    `hebbian-rua` 0.3.0 crashes on import with Python 3.12 and 3.13.
