"""Demo 1: take the block over the wall. If the gripper dies on the way, notice it and push the block around instead.

    pixi run wall                       nothing goes wrong
    pixi run wall --break-at lift       the gripper motor dies during the lift
    pixi run wall --break-at lift --record out/wall.mp4
    pixi run wall --sim-gripper          supervised gripper panel, simulator only
    pixi run wall --live-gripper ROBOT_ID    recorded Cloud session, manual enable
"""
import argparse
import asyncio
import json
import os
import signal
import sys
import time
from contextlib import suppress
from pathlib import Path

import cv2

from sim.link import SimLink
from sim.start import Sim
from so101.robot import Interrupted, MotionFailed, Rua, live_gripper

from . import layout as L
from .eyes import find_block
from .monitor import gripper_works, holding, watch_grip
from .planner import choose, push_route
from .skills import Skills

STAGES = ("start", "down", "lift", "carry")     # when a motor can be broken
MOST_TRIES = 12                                 # skills started before giving up


class Harness:
    def __init__(self, rua, work, at_stage=lambda stage: None):
        self.rua, self.robot, self.at_stage = rua, rua.robots[0], at_stage
        self.skills = Skills(self.robot)
        self.status, self.began, self.log = work / "status.json", time.monotonic(), []
        self.abilities = {"grip", "push"}
        self.used = []          # skills started, in order
        self.camera_free = asyncio.Event()
        self.camera_free.set()

    def say(self, text):
        line = f"{time.monotonic() - self.began:5.1f}s  {text}"
        print(line, flush=True)
        self.log.append(line)
        can = "  ".join(f"{a}: {'OK' if a in self.abilities else 'BROKEN'}" for a in ("grip", "push"))
        self.status.write_text(json.dumps({"headline": can, "log": self.log}))

    async def look(self):
        """Where the block is, or None after three pictures without a good view of it."""
        await self.skills.out_of_view()
        for _ in range(3):
            # Give the robot's own observation priority over the spectator.
            self.camera_free.clear()
            try:
                image = await self.rua.image("overhead")
            finally:
                self.camera_free.set()
            if block := find_block(image):
                return block
            await asyncio.sleep(.4)
        return None

    async def run(self):
        """True once the camera sees the block inside the goal."""
        self.say("goal: move the yellow block into the green square")
        while True:
            block = await self.look()
            if block is None:
                self.say("STOP: I can't see the block lying on the table")
                return False
            if max(abs(block[0] - L.GOAL[0]), abs(block[1] - L.GOAL[1])) < L.CLOSE:
                self.say("DONE: the camera sees the block in the goal")
                return True
            skill = choose(self.abilities)
            if skill is None or len(self.used) >= MOST_TRIES:
                self.say("STOP: nothing I can still do gets it there")
                return False
            self.used.append(skill)
            try:
                if not await getattr(self, skill)(block):
                    return False
            except MotionFailed as error:
                self.say(f"that move failed: {error}")
                await self.skills.rise()

    async def pick_and_place(self, block):
        plan = self.skills.pick_poses(block, L.GOAL)
        if plan is None:
            self.say("can't reach it with a grip from here, so push")
            self.abilities.discard("grip")
            return True
        here, there = plan
        self.say("plan: grip it and lift it over the wall")
        self.at_stage("start")
        try:
            await self.skills.pick(here, lambda: self.at_stage("down"))
            if not await holding(self.robot):
                raise Interrupted("the jaws closed on nothing")
            async with watch_grip(self.robot):
                self.at_stage("lift")
                await self.skills.lift(here)
                self.at_stage("carry")
                await self.skills.carry(there)
            await self.skills.let_go(there)
        except Interrupted as trouble:
            self.robot.clear_interrupts()
            self.say(f"noticed: {trouble}")
            await self.skills.rise()
            works, seen = await gripper_works(self.robot)
            if works:
                self.say("the gripper still works: just a slip, try again")
            else:
                self.abilities.discard("grip")
                self.say("told the jaws 0.8 0.3 0.8, they went " + " ".join(map(str, seen)))
                self.say("the gripper is dead: cross it off")
        return True

    async def push(self, block):
        jaw = await self.robot.opening()
        path, poses = await asyncio.to_thread(push_route, block, lambda a, b: self.skills.push_poses(a, b, jaw))
        if not poses:
            self.say("STOP: no way to push it from there")
            return False
        self.say(f"plan: push it around the wall, {len(path)} push{'es' if len(path) > 1 else ''} to go")
        await self.skills.push(poses)
        return True


def publish_frame(work, image):
    """Publish a single complete picture, never a backlog or a partial JPEG."""
    ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 89])
    if ok:
        temp = work / "side.tmp"
        temp.write_bytes(jpeg.tobytes())
        temp.replace(work / "side.jpg")


async def side_camera(rua, work, camera_free):
    """One request at a time, at most ten per second on the existing session."""
    while True:
        await camera_free.wait()
        started = time.monotonic()
        try:
            image = await rua.image("side")
            await asyncio.to_thread(publish_frame, work, image)
        except Exception as error:
            # Spectator camera failures must not interrupt the robot's own checks.
            print(f"Side camera unavailable ({type(error).__name__})", file=sys.stderr)
            await asyncio.sleep(.5)
        await asyncio.sleep(max(.02, .1 - (time.monotonic() - started)))


async def main(args, sim):
    link = SimLink(sim.work)

    def at_stage(stage):
        if stage == args.break_at:
            asyncio.get_running_loop().call_later(args.delay, link, "break")
    async with Rua(sim.arms) as rua:
        harness = Harness(rua, sim.work, at_stage)
        if args.picture:
            args.picture.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.picture), await rua.image("side"))
        feed = None
        if os.environ.get("SIM_VIEWER_DATA") == "1":
            feed = asyncio.create_task(side_camera(rua, sim.work, harness.camera_free))
        try:
            try:
                good = await harness.run()
            except MotionFailed as error:
                harness.say(f"STOP: {error}")
                good = False
            await asyncio.sleep(1)
        finally:
            if feed:
                feed.cancel()
                with suppress(asyncio.CancelledError):
                    await feed
        if args.picture:
            final = args.picture.with_stem(args.picture.stem + "_final")
            cv2.imwrite(str(final), await rua.image("side"))
    truth = link("state")
    inside = max(abs(truth["block"][0] - L.GOAL[0]), abs(truth["block"][1] - L.GOAL[1])) < (L.GOAL_SIZE - L.SIZE) / 2
    inside = inside and abs(truth["block"][2] - L.SIZE / 2) < L.TABLE_TOLERANCE
    took = time.monotonic() - harness.began
    print(f"RESULT {'GOOD' if good and inside else 'BAD'} said {good}, really inside {inside}, {took:.0f}s, "
          f"skills {harness.used}, wall touched {truth['wall']:.1f}s, block {truth['block']}", flush=True)
    return good and inside


async def gripper_panel(args, sim=None):
    from .control import serve_page

    loop = asyncio.get_running_loop()
    done = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        loop.add_signal_handler(sig, done.set)
    connection = Rua(sim.arms) if sim else live_gripper(args.live_gripper)
    async with connection as owner:
        robot = owner.robots[0] if sim else owner
        server = serve_page(loop, robot, "simulation" if sim else "live", args.live_gripper or robot.name)
        try:
            await done.wait()
        finally:
            await server.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--break-at", choices=STAGES, help="kill the gripper motor at this stage; the arm is not told")
    mode.add_argument("--live-gripper", metavar="ROBOT_ID", help="supervised gripper only, manually enabled Cloud arm")
    mode.add_argument("--sim-gripper", action="store_true", help="supervised gripper only, simulated arm")
    ap.add_argument("--delay", type=float, default=.3, help="seconds after the stage begins")
    ap.add_argument("--port", type=int, default=8792)
    ap.add_argument("--viewer", action=argparse.BooleanOptionalAction, help="show the live MuJoCo window")
    ap.add_argument("--picture", type=Path, help="save the initial view and a _final picture after the transfer")
    ap.add_argument("--record", type=Path)
    args = ap.parse_args()
    if args.live_gripper is not None or args.sim_gripper:
        try:
            if args.live_gripper is not None:
                if not args.live_gripper.strip() or args.record:
                    ap.error("Provide a robot ID. --record is for simulation only.")
                asyncio.run(gripper_panel(args))
            else:
                with Sim("demos.wall", port=args.port, record=args.record, viewer=args.viewer) as sim:
                    asyncio.run(gripper_panel(args, sim))
        except KeyboardInterrupt:
            pass
        except MotionFailed as error:
            sys.exit(str(error))
        except Exception as error:
            sys.exit(f"Gripper panel failed ({type(error).__name__}). Check the arm and connection.")
        sys.exit()
    with Sim("demos.wall", port=args.port, record=args.record, viewer=args.viewer) as sim:
        if os.environ.get("WALL_REPORT_WORK") == "1":
            print(f"SIM_WORK {sim.work}", flush=True)
        ok = asyncio.run(main(args, sim))
    sys.exit(not ok)
