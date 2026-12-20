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

Follow the [setup guide](docs/quickstart.md) for Linux or Apple Silicon Macs.
Once you have [Pixi](https://pixi.sh), run these commands from the repository root.

```bash
pixi run --locked setup   # install the environments, build RUA and run the tests
pixi run blocks           # move the red block over the wall in MuJoCo
```

## Sabotage console

After setup, run `pixi run console --headless` and open [http://127.0.0.1:8801](http://127.0.0.1:8801).
The first launch downloads the model and Three.js. Choose **Start sabotage run**, then
**Break the gripper** once the button turns red. **Close-up** shows the jaws. **Top** shows
the block’s path. Both follow the same local MuJoCo simulation. Omit `--headless` to use
the separate desktop MuJoCo window.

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

Docs are in [`docs/`](docs/index.md). Rules for AI coding agents are in [`AGENTS.md`](AGENTS.md).
