---
icon: lucide/folder-tree
---

# Code

```text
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
demos/wall/    today's demo: lift over the wall, or push around it
  layout.py      block, wall, goal and cameras
  scene.py       the simulated table, and how to break a motor
  eyes.py        finds the block in the picture
  planner.py     which skill, and which way around the wall
  skills.py      pick, carry, let go, push
  monitor.py     notices a dead gripper from the jaw readings
  harness.py     the main loop
demos/blocks/  18 blocks to pick from
  layout.py      block size and starting places
  scene.py       the simulated table
  pick.py        picks up one block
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
tests/         unit tests
```

## Add a demo

Make a folder in `demos/` whose `scene.py` has these four, then start it with `Sim("demos.your_folder")`:

| Name | What |
| --- | --- |
| `CAMERAS` | position, direction and size of each camera |
| `film_camera(arms)` | which camera to film with |
| `environment(arms)` | the table, as MuJoCo XML |
| `Scene` | `step` and `control`: what moves by itself, and resets |
