---
icon: lucide/folder-tree
---

# Code

```text
config.toml    wall demo settings for both runs
agent/         one controller for the normal and failed runs
  __main__.py    launch the simulator and score the result
  orchestrator.py  observe, decide, execute and check the goal
  decision.py    send synchronized overhead and wrist images to OpenAI and parse a skill choice
  live.py        assess two physical camera images without controlling the arm
  preview.py     switch the live MuJoCo camera
  eyes.py        check image locations and refine the cube centre
  planner.py     translate a skill to a target and plan local fallback routes
  skills.py      pick, carry, let go, push
  monitor.py     check jaw readings and watch for slips
  layout.py      validate measurements and convert to metres and radians
  scene.py       build the table and apply the optional motor lock
so101/         the arm, shared by every demo
  robot.py       move, grip, stop, read joints, take a picture (the only file that talks to RUA)
  ik.py          hand position to joint angles
  model.py       3D model of the arm
  camera.py      pixel to table position and back
sim/           the simulator, shared by every demo
  start.py       starts RUA and MuJoCo
  run.py         runs one demo's table
  link.py        resets, and true positions for scoring
  arm.toml       one simulated arm
  pair.toml      two simulated arms, 60 cm apart
demos/cups/    the cup demo
  layout.py      every measurement
  eyes.py        finds cups in the picture
  checker.py     "is the cup there?": camera and Jev must agree, OpenAI breaks ties
  skills.py      pick, place, stand up, move aside
  harness.py     shared decisions: goal, knocked cups, whose turn
  worker.py      each arm's own loop
  app.py         the live demo, with page.html
  scene.py       the simulated table
  trials.py      scored test builds
scripts/       build_rua.sh, load_keys.sh
website/       camera dashboard, 3D arm viewer and sabotage console
  console.py     run the simulator-only judge console on port 8801
  server.py      serve the site and read RUA Cloud feedback
  usb.py         capture the cropped Mac USB camera view for Arm 1
  monitor.py     publish the latest simulated frames and decisions
```

## Add a demo

Make a folder in `demos/` whose `scene.py` has these four, then start it with `Sim("demos.your_folder")`:

| Name | What |
| --- | --- |
| `CAMERAS` | position, direction and size of each camera |
| `film_camera(arms)` | which camera to film with |
| `environment(arms)` | the table, as MuJoCo XML |
| `Scene` | `step` and `control`: what moves by itself, and resets |
