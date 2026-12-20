"""Builds the pyramid in the simulator and scores it against the true cup positions.

    pixi run trial --seed 3 --knock          one run, with the judge knocking a cup off mid-build
    pixi run trial --record out/demo.mp4     one run, filmed
"""
import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

import numpy as np

from sim.link import SimLink
from sim.start import Sim, add_viewer_argument
from so101.ik import ArmIK
from so101.model import arm_model
from so101.robot import Robot, Rua

from . import layout as L
from .harness import Harness

ap = argparse.ArgumentParser()
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--port", type=int, default=8792)
ap.add_argument("--arms", type=int, default=2, choices=(1, 2))
ap.add_argument("--lose", choices=("left", "right"), help="cut this arm's power mid-build")
ap.add_argument("--goal", default="3-2-1", choices=L.GOALS)
ap.add_argument("--then", choices=L.GOALS, help="change to this goal mid-build")
ap.add_argument("--knock", action="store_true", help="the judge knocks a cup off after a random placement")
ap.add_argument("--alone", action="store_true", help="nobody answers when the robot asks for help")
ap.add_argument("--stops", type=int, default=0, help="press Stop this many times at random moments, then Resume")
ap.add_argument("--limit", type=float, default=240)
ap.add_argument("--record", type=Path)
add_viewer_argument(ap)
args = ap.parse_args()


def standing(truth, slots):
    """Scored on the simulator's truth, not on what the robot believes."""
    ok = set()
    for slot in slots:
        for cup in truth["cups"]:
            if np.linalg.norm(np.array(cup["pos"]) - L.SLOTS[slot]) < .025 and cup["up"] > .97:
                ok.add(slot)
    return ok


async def judge(harness, link, rng, report):
    """Waits for a random number of verified cups, then flicks one that has nothing on top."""
    after = int(rng.integers(2, 6))
    while len(harness.verified) < after:
        await asyncio.sleep(.05)
    await asyncio.sleep(rng.uniform(.5, 5))
    up = standing(link("truth"), L.SLOTS)
    top = [s for s in up if not any(s in L.SUPPORTS[u] for u in L.SUPPORTS if u in up)]
    slot = str(rng.choice(sorted(top)))
    x, y, z = L.SLOTS[slot]
    report["knock"] = slot
    print(f"        JUDGE flicks {slot}", flush=True)
    for _ in range(4):      # until it really falls: a light flick only nudges it
        link("flick", target=[x, y, z + .055], direction=[float(rng.uniform(-.6, .6)), 1.0])
        await asyncio.sleep(2)
        if slot not in standing(link("truth"), [slot]):
            return


async def trace(harness, link, path):
    """The true cup poses and the hand, five times a second, for finding out why a run failed."""
    start = time.monotonic()
    model = arm_model()
    ik = ArmIK(model)
    with open(path, "w") as out:
        while True:
            row = {"t": round(time.monotonic() - start, 2), "cups": link("truth")["cups"]}
            for w in harness.workers:
                hand, _ = ik.fk(await w.robot.joints(), L.GRASP_R)
                row[w.name] = {"hand": np.round(L.to_world(w.name, hand), 4).tolist(), "doing": w.doing,
                               "jaws": round(await w.robot.opening(), 3)}
            out.write(json.dumps(row) + "\n")
            await asyncio.sleep(.2)


async def press_stop(harness, rng, report):
    """Presses Stop at random moments and measures how long any arm keeps moving."""
    report["stop_seconds"] = []

    async def joints():
        return np.concatenate([await w.robot.joints() for w in harness.workers])
    for _ in range(args.stops):
        await asyncio.sleep(rng.uniform(4, 14))
        harness.stop()
        pressed = time.monotonic()
        before, still = await joints(), pressed
        while time.monotonic() - pressed < 1.5:
            await asyncio.sleep(.04)
            now = await joints()
            if np.abs(now - before).max() > .004:
                still = time.monotonic()
            before = now
        report["stop_seconds"].append(round(still - pressed, 2))
        harness.resume()


async def lose_arm(harness, rng, report):
    """Cuts one arm's power at a random moment while its hand is away from the pyramid."""
    worker = next(w for w in harness.workers if w.name == args.lose)
    await asyncio.sleep(rng.uniform(12, 30))
    while harness.turn is worker:
        await asyncio.sleep(.02)
    print(f"        POWER CUT: {args.lose} arm", flush=True)
    report["lost"] = args.lose

    arm = worker.robot.arm
    report["lost_arm"] = arm
    await arm.stop()
    await arm.disable()

    async def dead(*_, **__):
        raise ConnectionError("no power")

    class Unplugged:
        """Still reports where it is, like a limp arm being read over the cable, but refuses to move."""
        enable = start_job = stop = dead

        def __getattr__(self, name):
            return getattr(arm, name)
    worker.robot.arm = Unplugged()


async def helper(harness, link, report):
    """A person who, three seconds after the robot asks, takes fallen cups away and stands them in empty supply spots."""
    report["helped"] = 0
    while True:
        await asyncio.sleep(.1)
        if harness.waiting_for_person:
            await asyncio.sleep(3)
            if arm := report.pop("lost_arm", None):
                await arm.enable()
                limp = Robot(arm)
                limp.q = await limp.joints()
                await limp.move([1.3, -1.2, 1.2, .6, 0], purpose="a person turns the dead arm aside")
                print("        PERSON turns the dead arm aside", flush=True)
                continue
            cups = [c["pos"] for c in link("truth")["cups"]]
            link("tidy", spots=[s for s in L.supply(tuple(w.name for w in harness.workers)) if all(np.hypot(c[0] - s[0], c[1] - s[1]) > .09 for c in cups)])
            report["helped"] += 1
            print("        PERSON puts the fallen cups back in the supply", flush=True)
            await asyncio.sleep(2)


async def change_goal(harness):
    while len(harness.verified) < 2:
        await asyncio.sleep(.05)
    await asyncio.sleep(2.5)
    harness.set_goal(args.then)


async def main(sim):
    rng, link = np.random.default_rng(args.seed), SimLink(sim.work)
    link("reset", seed=args.seed, jitter=.008)
    report = dict(seed=args.seed, knock=None)
    async with Rua(sim.arms) as rua:
        harness = Harness(rua, arm_model, sim.work / "status.json")
        harness.goal = set(L.GOALS[args.goal])
        extra = [asyncio.create_task(trace(harness, link, sim.work / "trace.jsonl"))]
        if args.knock:
            extra.append(asyncio.create_task(judge(harness, link, rng, report)))
        if not args.alone:
            extra.append(asyncio.create_task(helper(harness, link, report)))
        if args.stops:
            extra.append(asyncio.create_task(press_stop(harness, rng, report)))
        if args.lose:
            extra.append(asyncio.create_task(lose_arm(harness, rng, report)))
        if args.then:
            extra.append(asyncio.create_task(change_goal(harness)))
        start = time.monotonic()
        try:
            believed = await asyncio.wait_for(harness.build(), args.limit)
        except TimeoutError:
            believed = False
        report["seconds"] = round(time.monotonic() - start, 1)
        for task in extra:
            task.cancel()
        await asyncio.sleep(1.5)
        up = standing(link("truth"), L.SLOTS)
        report.update(believed=believed, success=up == harness.goal, standing=sorted(up), **harness.stats)
    report.pop("lost_arm", None)
    print("RESULT", json.dumps(report), flush=True)
    return report["success"]


with Sim("demos.cups", port=args.port, record=args.record, arms=args.arms, viewer=args.viewer) as sim:
    print("logs in", sim.work, flush=True)
    good = asyncio.run(main(sim))
sys.exit(not good)
