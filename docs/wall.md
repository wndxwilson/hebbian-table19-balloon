---
icon: lucide/box
---

# Wall demo

!!! note "In progress"
    In the simulator the arm lifts the block over the wall and notices a dead gripper. Pushing is being built, and a
    simple rule picks the skill: OpenAI is **planned**.

## Scene

```text
            ARM

             ║
   [block]   ║   [ GOAL ]
             ║
            WALL           pushes go around the far end
```

Sizes and positions are in `demos/wall/layout.py`: one 25 mm block on the left, a 7 cm goal square on the right.
The wall between them is a black power bank, 60 × 90 × 20 mm, standing on its long edge (60 mm high) and pointing away
from the arm. Its near end is 120 mm in front of the arm's base origin.
`demos/blocks/` has 18 blocks on two sides of the arm, for stacking later.

**Turn the blocks to face the arm.** Blocks in a straight grid tilt the jaws, and many picks failed.

## Sequence

```mermaid
graph TD
  A["① Command<br/>put the red block in the goal"] --> B["② Look<br/>camera finds block, wall, goal"]
  B --> C["③ Decide<br/>a rule picks one skill<br/>(OpenAI: planned)"]
  C --> D["④ Check<br/>can the arm still do it?"]
  D --> E["⑤ Do<br/>RUA moves the arm"]
  E --> F{"⑥ Verify<br/>did it really work?"}
  F -->|"goal reached"| G["✅ Done"]
  F -->|"not there yet"| B
  F -->|"failed: cross off that ability"| B
  D -->|"nothing can work"| H["🛑 Stop and say so"]
```

| Who | Decides |
| --- | --- |
| Person | the goal, and what breaks |
| A rule now, OpenAI later | which skill to use next |
| Our code | how to move, and whether it is safe and in reach |
| Monitor | whether something failed. Nobody tells it |

## What breaks

| Failure | The arm can still | Order |
| --- | --- | --- |
| Gripper | push | first |
| Wrist rotation locks | grip blocks that already face the right way | second |
| Shoulder or elbow | too little, and it may drop | avoid |

## Cameras

| Camera | Job |
| --- | --- |
| Third person, high, looking down | finds block, wall and goal, and checks the result. Fix it firmly: if it moves, every position is wrong |
| On the arm | backup: is the block really in the gripper? |
