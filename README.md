# Table 19: a robot arm that finds another way

An SO-101 arm loses its grip partway through a job, notices, and finishes another way.
Built at the Physical AI Hackathon (Hebbian Robotics × OpenAI), 20/12/2026.

![18 blocks on the simulated table](docs/images/blocks.png)

| Demo | Status, in the simulator |
| --- | --- |
| **Wall** `demos/wall`: lift a block over a wall; if the gripper dies, push it around | lifting over and noticing the failure work; pushing is in progress |
| **Cups** `demos/cups`: two arms build a pyramid and rebuild it when knocked ([video](media/two_arms.mp4)) | works |
| **Blocks** `demos/blocks`: 18 blocks to pick from | picking works |

## SO-101 viewer

Install [Pixi](https://pixi.sh) and run these commands from the repository root.
The viewer skips the local RUA server build. The first launch downloads Three.js and the arm model.

```bash
pixi run rua auth login  # Skip if already signed in or only trying Simulation
pixi run viewer
```

Open [http://127.0.0.1:8191](http://127.0.0.1:8191) in a WebGL-enabled browser.
Drag to orbit, scroll to zoom, or select **Side** or **Top**. Press Ctrl+C in the terminal to stop.
In **Live**, click the wrist feed to expand it. Press Esc to exit fullscreen. Simulation pauses the feed.

| Mode | What you control |
| --- | --- |
| **Live** | Move the camera while the model follows the physical arm. If feedback stops, the pose freezes. |
| **Simulation** | Move five joints and the gripper with sliders. Only the on-screen model moves. |

If your account has multiple robots, run `pixi run rua arms robots` to find the ID.
Replace `ROBOT_ID` in `RUA_ROBOT=ROBOT_ID pixi run viewer` to start the viewer for that robot.

## Start

Install [pixi](https://pixi.sh). On a Mac (Apple Silicon, macOS 14 or newer) also run `xcode-select --install` once. Then:

```bash
git clone git@github.com:wndxwilson/hebbian-table19-balloon.git
cd hebbian-table19-balloon
pixi run build-rua     # once, about 5 minutes
pixi run test          # quick check
pixi run blocks        # move the red block over the wall from left to right
pixi run blocks --block red0  # pick one of 18 blocks
pixi run wall          # lift a block over the wall
pixi run sim           # cup demo at http://127.0.0.1:8800
pixi run serve         # the docs
```

The Mac setup has not been tried on a real Mac yet.

Docs are in [`docs/`](docs/index.md). Rules for AI coding agents are in [`AGENTS.md`](AGENTS.md).
