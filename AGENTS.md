# AGENTS.md

Rules for AI coding agents in this repo: Table 19 at the Physical AI Hackathon (Hebbian Robotics × OpenAI), 20/12/2026.
Docs for people: `docs/`. Read `docs/index.md` first.

## What we are building

An SO-101 arm moves a block to a goal. Its gripper, later a joint, fails partway. It **notices from its own readings**,
keeps the same goal and **finishes another way**. The cup demo is finished: keep it working, don't extend it.

| Judged on | So |
| --- | --- |
| Innovation & Creativity | it changes its plan, it does not just retry |
| Reliability | one scene that works every time beats three that sometimes do; count the runs |
| X Factor | a judge breaks something, live |
| Style | the screen shows what the robot believes and why it switched |

Deadlines: feature freeze 15:00, film 16:00, submit 17:00. After 15:00, fixes only.

## Layout

| Folder | What |
| --- | --- |
| `so101/` | the arm, shared by every demo. `robot.py` is the only file that talks to RUA |
| `sim/` | the MuJoCo simulator, shared by every demo |
| `website/` | Three.js SO-101 viewer. `public/viewer.js` controls the camera and local pose. `server.py` serves the latest measured pose at `GET /state` |
| `demos/wall/` | today's demo: over the wall, or around it |
| `demos/blocks/` | 18 blocks to pick from |
| `demos/cups/` | the finished cup demo |
| `docs/` | Zensical site, page list in `zensical.toml` |
| `third_party/`, `out/`, `.env` | local only, never committed |

`so101/` and `sim/` must not import from `demos/`. Demos must not import from each other.

Keep the viewer read-only. Use `observe_arm(client)` and `wrist_frames(client)` in `so101/robot.py` for Cloud feedback.
Never enter the `Rua` context from the viewer. It enables the motors on entry and stops them on exit.
Simulation sliders change only the browser model. Keep Cloud credentials on the server.

## Stack

RUA moves the arm, OpenAI picks the next skill, MuJoCo is for practice, our own code detects failures.
**Discuss before adding anything to this list.** Jev is only used by the cup demo. Decided against: LeRobot, SpecRUA, ROS.

## Environment

Everything runs through **pixi**, on Linux and Apple Silicon Macs. Never install with system `pip`, `conda`, `brew` or `apt`.
Settings go in `pixi.toml`, keys in `.env`.

| Check | Command |
| --- | --- |
| Unit tests | `pixi run test` |
| SO-101 viewer | `pixi run viewer` ([quick setup](README.md#so-101-viewer)) |
| Over the wall; add `--break-at lift` to kill the gripper | `pixi run wall` |
| Pick one block | `pixi run blocks` |
| Build a cup pyramid and score it | `pixi run trial` |
| Docs | `pixi run docs`, must say `No issues found` |

The simulator runs in real time. To save time, run several at once, each with its own `--port`, at least 10 apart
(camera port = port + 1000).

## Rules

- **Never tell the robot that something broke.** The "break" button only breaks it. The monitor finds out from the joints,
  the gripper and the camera.
- **OpenAI picks a skill from a list.** It never sends joint angles. Our code checks reach and safety first.
- If OpenAI is slow or offline, a simple rule picks the next skill. The demo must not freeze.
- If nothing can work, stop safely and say so. Never report success without checking.
- Stop must halt the arm at any moment.
- The same skills run in the simulator and on the real arm. Only the simulator may know true positions, and only for scoring.
- Measurements live in the demo's `layout.py`, not in other files.
- Real arm: slow first, a hand on the power switch, and ask a person before the first move.

## Working here

- Talk first when asked to discuss. When asked to build, build it and test it.
- Give one recommendation, not a list of options.
- Write short, plain English. Show a table, diagram or picture before paragraphs.
- Read before editing. Keep changes inside the request: no extra refactors or dependencies.
- Say what was tested and how many times. Say plainly what was not, above all on the real arm or a Mac.
- Commit or push only when asked. **No AI attribution** in commits or pull requests: no co-author lines, no "generated with".
- Secrets never go into code, logs or commits.
- Stop every simulator you start. Never kill processes you did not start.
- Docs: one fact in one place. Mark anything not built yet as **planned**.
