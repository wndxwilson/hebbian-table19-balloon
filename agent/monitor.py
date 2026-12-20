"""Notices trouble from the arm's own readings. Nothing here is ever told that a motor broke."""
import asyncio
from contextlib import asynccontextmanager

from . import layout as L

HELD = (0.12, 0.42)     # jaw angles that mean a block is between the fingers
DRIFT = 0.05            # the jaws moved this much while holding: the block has gone
FOLLOWS = 0.15          # a healthy gripper gets this close to where it was sent


def abilities(jaw):
    """Use the measured opening. A closed jaw can push without exercising the motor."""
    if abs(jaw - L.CLOSED) <= DRIFT:
        return {"push"}
    if abs(jaw - L.OPEN) <= FOLLOWS:
        return {"grip", "push"}
    return set()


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
