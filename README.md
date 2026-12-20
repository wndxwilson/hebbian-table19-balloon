# Table 19: a robot arm that finds another way

An SO-101 arm loses its grip partway through a job, notices, and finishes another way.
Built at the Physical AI Hackathon (Hebbian Robotics × OpenAI), 20/12/2026.

![18 blocks on the simulated table](docs/images/blocks.png)

| Demo | Status, in the simulator |
| --- | --- |
| **Wall** `demos/wall`: lift a block over a wall; if the gripper dies, push it around | lifting over and noticing the failure work; pushing is in progress |
| **Cups** `demos/cups`: two arms build a pyramid and rebuild it when knocked ([video](media/two_arms.mp4)) | works |
| **Blocks** `demos/blocks`: 18 blocks to pick from | picking works |

## Start

Install [pixi](https://pixi.sh). On a Mac (Apple Silicon, macOS 14 or newer) also run `xcode-select --install` once. Then:

```bash
git clone git@github.com:wndxwilson/hebbian-table19-balloon.git
cd hebbian-table19-balloon
pixi run build-rua     # once, about 5 minutes
pixi run test          # quick check
pixi run blocks        # pick up a block
pixi run wall          # lift a block over the wall
pixi run sim           # cup demo at http://127.0.0.1:8800
pixi run serve         # the docs
```

The Mac setup has not been tried on a real Mac yet.

Docs are in [`docs/`](docs/index.md). Rules for AI coding agents are in [`AGENTS.md`](AGENTS.md).
