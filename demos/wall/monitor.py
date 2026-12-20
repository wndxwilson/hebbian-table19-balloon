"""Notices trouble from the arm's own readings. Nothing here is ever told that a motor broke."""
import asyncio
from contextlib import asynccontextmanager

HELD = (0.12, 0.42)     # jaw angles that mean a block is between the fingers
DRIFT = 0.05            # the jaws moved this much while holding: the block has gone
FOLLOWS = 0.15          # a healthy gripper gets this close to where it was sent


async def holding(robot):
    return HELD[0] < await robot.opening() < HELD[1]


@asynccontextmanager
async def watch_grip(robot):
    """While a block is being carried: stop the arm at once if the jaws move by themselves, twice in a row."""
    held = await robot.opening()

    async def watch():
        strikes = 0
        while strikes < 2:
            await asyncio.sleep(.04)
            strikes = strikes + 1 if abs(await robot.opening() - held) > DRIFT else 0
        robot.request_interrupt("the jaws moved by themselves", now=True)
    task = asyncio.create_task(watch())
    try:
        yield
    finally:
        task.cancel()


async def gripper_works(robot):
    """Send the empty jaws open, closed and open, and see whether they go. Tells a dead motor from a mere slip."""
    seen = []
    for wanted in (0.8, 0.3, 0.8):
        await robot.gripper(wanted)
        seen.append(round(await robot.opening(), 2))
    return all(abs(a - b) < FOLLOWS for a, b in zip(seen, (0.8, 0.3, 0.8))), seen
