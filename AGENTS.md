# Table 19

Read [docs/index.md](docs/index.md) first. See [docs/code.md](docs/code.md) for the file map
and [docs/wall.md](docs/wall.md) for the scene and agent modes.

| Pixi command | Purpose |
| --- | --- |
| `pixi run normal` | Move the red cube from left to right over the wall |
| `pixi run failed` | Lock a motor at startup. By default the jaws stay shut and the arm pushes around the wall |
| `pixi run viewer` | View live feedback or adjust the browser model with sliders |
| `pixi run trial` | Score a cup build |
| `pixi run docs` | Build the docs and check for `No issues found` |

## Code and configuration

- Use Pixi on Linux and Apple Silicon Macs. Keep tasks and dependencies in `pixi.toml`.
- Edit `config.toml` for the wall demo. Each scene's `layout.py` owns measurements and unit conversions.
- Keep keys in `.env`, out of code, logs and commits. Keep `third_party/` and `out/` local.
- Both runs use `agent/orchestrator.py`. OpenAI is required by default. Only `auto` allows offline fallback.
- Keep `so101/` and `sim/` independent of demo code. Load scenes dynamically.
- Keep `demos/cups/` working and separate from `agent/`. Leave Jev confined to cups. Discuss stack changes first.

## Robot and viewer safety

- Only the simulator applies faults. Infer capabilities from camera and joint readings. Never tell the agent which motor failed.
- OpenAI selects an available skill. Keep joint commands in code and check reach and collisions before motion.
- Keep skills shared across simulation and hardware. Only `so101/robot.py` talks to RUA.
- Keep stop available throughout motion. If no safe action exists, stop and explain why.
- Confirm success with the camera. Use simulator ground truth only for scoring.
- Ask a person before the first real move. Start slowly with a hand on the power switch.
- Keep `website/` read-only. Use `observe_arm`, `camera_names` and `camera_frame` for live data. Never enter `Rua` from the viewer.
  Keep credentials on the server and sliders local to the browser.

## Working here

- Read before editing. Discuss when asked, give one recommendation and keep changes in scope.
- Write briefly in plain English. Lead with a table or diagram when useful. Document each fact once and label planned work.
- Verify changes unless the user reserves the runs. Report run counts and untested paths, especially Mac and hardware.
- Space concurrent simulator ports at least 10 apart. Stop every simulator you start and leave other processes alone.
- Commit or push only on request. Omit AI attribution from commits and pull requests.
- Hackathon on 20 December 2026. Fixes only after 15:00, filming at 16:00, submission at 17:00.
