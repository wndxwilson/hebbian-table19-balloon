---
icon: lucide/house
---

# Overview

**A robot arm loses its grip partway through a job, notices, and finishes another way.** Same goal, new plan, no human help.

![18 blocks on the simulated table](images/blocks.png)

```mermaid
graph LR
  A["🎯 Goal<br/>red block to the goal"] --> B["🦾 Plan A<br/>grip and lift over the wall"]
  B --> C["💥 Gripper fails"]
  C --> D["👀 Notices<br/>from its own readings"]
  D --> E["🧠 New plan<br/>push around the wall"]
  E --> F["✅ Same goal reached"]
```

## What works today

| Part | Simulator | Real arm |
| --- | --- | --- |
| Pick up any of 18 blocks | ✅ | not tried |
| Lift the block over the wall | ✅ | not tried |
| Notice a dead gripper and cross it off | ✅ | not tried |
| Push the block around the wall | in progress | not tried |
| OpenAI picks the new plan | planned | planned |
| Cup pyramid with two arms, recovers from knocks | ✅ | not tried |

## Stack

| Part | Job |
| --- | --- |
| [RUA](https://github.com/Hebbian-Robotics/rua) | moves the arm, reads the joints, takes pictures |
| OpenAI | picks the next skill when the plan has to change (planned) |
| MuJoCo | the simulator |
| Our code | finds the blocks, plans the motion, notices failures |
