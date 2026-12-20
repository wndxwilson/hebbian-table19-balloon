"""Shows the 18 blocks in the simulator and picks one up.

    pixi run blocks --block red0         one arm, picture in out/blocks.png
    pixi run blocks --arms 2 --record out/blocks.mp4
"""
import argparse
import asyncio
import sys
from pathlib import Path

import cv2
import numpy as np

from sim.link import SimLink
from sim.start import Sim
from so101.ik import ArmIK, grasp_box
from so101.model import arm_model
from so101.robot import Rua

from . import layout as L
from .scene import film_camera

OPEN, CLOSED = 0.46, 0.0        # jaw angles: around a block but not touching the next one, and squeezing it
SIDE = 0.010                    # gap beside the fixed finger on the way down: with 6 mm it sometimes lands on the block
RADIUS = L.SIZE / 2


def reach(ik, block):
    """Joints above, around and gripping a block at (x, y, z, heading). None if out of reach."""
    return grasp_box(ik, np.array(block[:3]) + [0, 0, L.GRIP_UP], block[3], RADIUS, SIDE, L.PAN_X)


async def main(args, sim):
    link, name = SimLink(sim.work), args.block
    async with Rua(sim.arms) as rua:
        picture = await rua.image(film_camera(sim.arms))
        args.picture.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.picture), picture)
        before, ik = link("state")["blocks"], ArmIK(arm_model())
        at = before[name]
        for robot in sorted(rua.robots, key=lambda r: np.hypot(*L.to_arm(r.name, at)[:2])):     # nearest arm first
            if poses := reach(ik, L.to_arm(robot.name, at)):
                break
        else:
            print(f"{name} is out of reach")
            return False
        above, around, grip = poses
        await robot.move(above, speed=.8, purpose="above the block", jaws=OPEN)
        await robot.gripper(OPEN)
        await robot.move(around, speed=.8, purpose="down")
        await robot.move(grip, speed=.5, purpose="against the block")
        await robot.gripper(CLOSED)
        await robot.move(above, speed=.8, purpose="lift")
        await asyncio.sleep(1)
        cv2.imwrite(str(args.picture.with_stem(args.picture.stem + "_held")), await rua.image(film_camera(sim.arms)))
        after = link("state")["blocks"]
        raised = after[name][2] - at[2]
        moved = [n for n in L.NAMES if n != name and np.linalg.norm(np.subtract(after[n][:3], before[n][:3])) > .003]
        print(f"RESULT {robot.name} arm: {name} raised {raised * 1000:.0f} mm; other blocks moved: {moved or 'none'}", flush=True)
        return raised > .05 and not moved


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--block", default="red0", choices=L.NAMES)
    ap.add_argument("--arms", type=int, default=1, choices=(1, 2))
    ap.add_argument("--port", type=int, default=8792)
    ap.add_argument("--viewer", action=argparse.BooleanOptionalAction, help="show the live MuJoCo window")
    ap.add_argument("--picture", type=Path, default=Path("out/blocks.png"))
    ap.add_argument("--record", type=Path)
    args = ap.parse_args()
    with Sim("demos.blocks", port=args.port, record=args.record, arms=args.arms, viewer=args.viewer) as sim:
        good = asyncio.run(main(args, sim))
    sys.exit(not good)
