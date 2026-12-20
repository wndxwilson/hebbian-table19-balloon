---
icon: lucide/house
---

# Overview

**One goal, two runs.** An SO-101 moves a red cube into the green square. It can lift the cube
over the wall or push it around the far end with the jaws closed.

```mermaid
graph LR
  A["Read the camera and joints"] --> B["OpenAI locates the objects and selects a skill"]
  B --> C["Check motion and execute through RUA"]
  C --> D{"Inside the goal?"}
  D -->|No| A
  D -->|Yes| E["Done"]
```

## What works today

| Part | Simulator | Real arm |
| --- | --- | --- |
| Push the block around the wall with the jaws closed | ✅ | not tried |
| OpenAI vision and skill selection | implemented, untested | read-only suggestions implemented, untested |
| Cup pyramid with two arms, recovers from knocks | ✅ | not tried |

## Stack

| Part | Job |
| --- | --- |
| [RUA](https://github.com/Hebbian-Robotics/rua) | moves the arm, reads the joints, takes pictures |
| OpenAI | locates the cube, wall and goal and selects a skill from the available list |
| MuJoCo | the simulator |
| Our code | checks the cube position, plans the motion and detects failures |
