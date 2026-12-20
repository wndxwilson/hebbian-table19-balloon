# Table 19: a robot arm that finds another way

Move the red cube to the green square. OpenAI sees the overhead and active wrist cameras and chooses one skill at a time.
RUA runs the checked motion in MuJoCo. Both scenarios use the same controller.
Built at the Physical AI Hackathon (Hebbian Robotics × OpenAI), 20/12/2026.

## Browser controls

After setup, run **`pixi run main`**. It opens [Table 19](http://127.0.0.1:8191).
Close any old viewer or running demo first. Use **Simulation** to select the working arm,
failure arm and motor, edit the scene or initial joints and start or stop a run.
Changes apply to that run only. For a wall-free lift, choose **Two arms · Pick & place**,
leave **MuJoCo window** checked and press **Start**. Both closed hands carry the cube together.
In **Real**, **Start** authorizes physical Arm 1 movement immediately
after the camera, feedback and route checks. There is no second prompt.
Edit [agent/guide.md](agent/guide.md) to change Astra's real-arm guidance.
**Live Astra** previews decisions from both cameras without moving the arm.
**Stop both arms** requests a stop on the Cloud and local controllers in parallel.
Check each result in the log. A live camera alone does not establish a motor connection.
Read the [physical setup](docs/wall.md#supervised-arm-1) before using it.

## Run the wall demo

Install [Pixi](https://pixi.sh). On an Apple Silicon Mac use macOS 14 or newer and run
`xcode-select --install` once. From the repository root, run `pixi run --locked setup`
once. Set `OPENAI_API_KEY` in the local, ignored `.env` file.

| Command | Simulation |
| --- | --- |
| `pixi run normal` | Healthy gripper. Pick up the cube, lift it over the wall and release it. |
| `pixi run failed` | Configured motor locked from startup. With the default gripper fault, push around the wall. |

Both runs require OpenAI by default. Set `mode = "auto"` under `[agent]` to allow offline fallback.
Both commands serve the [three-camera dashboard](http://127.0.0.1:8191/cameras).
In MuJoCo press **O** for overhead or **V** for the active wrist. Press the same key again to orbit.
Close the MuJoCo window between runs. Use `--no-viewer` to run offscreen.

Edit [config.toml](config.toml) and restart to change the working arm, failed motor, cube,
power bank, goal, home pose or agent settings. See [wall setup](docs/wall.md) and the [code map](docs/code.md).

Both commands start [agent/__main__.py](agent/__main__.py).
[orchestrator.py](agent/orchestrator.py) runs the control loop,
[decision.py](agent/decision.py) asks OpenAI for a skill and
[skills.py](agent/skills.py) executes the motion through RUA.

See the [quickstart](docs/quickstart.md) for other commands, including the [cup demo](media/two_arms.mp4).

## Sabotage console

After setup, run `pixi run console --headless` in the repository root and open
[the judge’s page](http://127.0.0.1:8801). The first launch downloads the SO-101 model
and Three.js. The side camera and the arm model follow the same local MuJoCo simulation.
This demo uses a yellow block and needs no robot login or OpenAI key.

Select **Start control** to watch the arm move the block with sabotage disabled.
When it finishes, select **Start sabotage**. You can also start each run from a second terminal.

```bash
curl -X POST http://127.0.0.1:8801/api/start -H 'Content-Type: application/json' -d '{"mode":"control"}'
```

Wait until the run ends, then start a sabotage run.

```bash
curl -X POST http://127.0.0.1:8801/api/start -H 'Content-Type: application/json' -d '{"mode":"sabotage"}'
```

When both views are live, press **SABOTAGE GRIPPER** once during the lift. Both views
keep running. If a view stalls, the button stays disabled until it reconnects.
Check `curl http://127.0.0.1:8801/api/status` for the run phase and verdict.
Use `pixi run console` without `--headless` for the separate desktop MuJoCo window.

## SO-101 viewer

To keep the dashboard open between runs, start it in a second terminal before launching the demo.

```bash
pixi run rua auth login  # Skip if already signed in or only trying Simulation
pixi run viewer
```

Open [the live robot and wrist camera](http://127.0.0.1:8191/live) on the computer where
you signed in. This read-only view needs no OpenAI key or USB camera. Each panel shows
**Live** only while fresh readings arrive. **Reference model** means joint feedback is unavailable.

For the full dashboard open [http://127.0.0.1:8191](http://127.0.0.1:8191).
Click a camera to expand it. Press Esc to exit fullscreen.

| Mode | What you see |
| --- | --- |
| **Simulation** | Both simulated wrists, overhead, agent decisions and the latest OpenAI images |
| [**Live**](http://127.0.0.1:8191/cameras?mode=live) | Both wrists and the USB overhead view. In the read-only viewer, **Start** requests one assessment of Arm 1 and overhead. |
| **Arm viewer** | 3D pose and joint sliders in Simulation, or read-only physical feedback in Live |

The 3D viewer downloads Three.js and the arm model on first use. See [camera setup](docs/wall.md#camera-view).

Live mode uses `robot.cloud_robot` in `config.toml`. Set the published wrist camera name
separately in `live_cameras.arm1`. To override the robot for one launch, find its ID
with `pixi run rua arms robots` and run `RUA_ROBOT=ROBOT_ID pixi run viewer`.

Docs are in [`docs/`](docs/index.md). Rules for AI coding agents are in [`AGENTS.md`](AGENTS.md).
