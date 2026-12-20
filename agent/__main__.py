"""Launch the simulated table, run the agent, then score the result."""
import argparse
import asyncio
import os
import sys
from pathlib import Path

import cv2

from sim.link import SimLink
from sim.start import Sim, add_viewer_argument
from so101.robot import Rua
from website.monitor import Monitor
from website.server import start_dashboard

from . import decision, layout as L
from .orchestrator import Orchestrator


async def run(sim, openai, picture):
    async with (decision.connection(openai) as client, Rua(sim.arms) as rua,
                Monitor(rua, sim.port, L.ACTIVE_ARM, L.AGENT_MODEL if client else None) as monitor):
        if L.DUAL:
            from .dual import Cooperative
            controller = Cooperative(rua, sim.work, monitor, client, require_agent=openai is True)
        else:
            controller = Orchestrator(rua, sim.work, monitor, client, require_agent=openai is True)
        if client:
            wrist = "both wrists" if L.DUAL else f"arm {L.ACTIVE_ARM} wrist"
            print(f"OpenAI vision: {L.AGENT_MODEL} | overhead + {wrist} per decision", flush=True)
        if sim.viewer:
            print("MuJoCo: O for overhead, V for wrist. Press the same key again to orbit.", flush=True)
        if picture:
            picture.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(picture), await rua.image("side"))
        confirmed = await controller.run()
        # Leave a recent frame from each camera even if the page opens after the run.
        monitor.refresh.set()
        await asyncio.sleep(1)
        if picture:
            final = picture.with_stem(picture.stem + "_final")
            cv2.imwrite(str(final), await rua.image("side"))

    # Only score with simulator truth, after the controller has finished.
    truth = SimLink(sim.work)("state")
    block = truth["block"]
    inside = max(abs(block[i] - L.GOAL[i]) for i in (0, 1)) < (L.GOAL_SIZE - L.SIZE) / 2
    on_table = abs(block[2] - L.SIZE / 2) < L.TABLE_TOLERANCE
    good = confirmed and inside and on_table
    if L.DUAL:
        good = good and truth["lift"] >= L.CARRY/2 and truth["carried"] >= abs(L.GOAL[1]-L.BLOCK[1])*.7
        result = "Success" if good else "Incomplete"
        controller.say(f"{result} · two-hand lift {truth['lift']*1000:.1f} mm, carry {truth['carried']*1000:.1f} mm")
    print(f"RESULT {'GOOD' if good else 'BAD'} camera={confirmed} inside={inside} on_table={on_table} "
          f"skills={controller.used} wall contact={truth['wall']:.2f}s block={block}", flush=True)
    return good


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--failed", action="store_true", help=f"lock the motor selected in {L.CONFIG.name} at startup")
    parser.add_argument("--openai", action=argparse.BooleanOptionalAction,
                        default={"openai": True, "auto": None, "local": False}[L.AGENT_MODE],
                        help=f"require OpenAI or use --no-openai for local planning (configured mode: {L.AGENT_MODE})")
    parser.add_argument("--port", type=int, default=8792)
    add_viewer_argument(parser)
    parser.add_argument("--picture", type=Path, help="save the initial view and a _final picture")
    parser.add_argument("--record", type=Path)
    args = parser.parse_args()
    if args.openai and not os.getenv("OPENAI_API_KEY", "").strip():
        parser.error("OpenAI mode requires OPENAI_API_KEY in .env")
    if args.openai is None and not os.getenv("OPENAI_API_KEY"):
        print("No OpenAI key. Using the local planner in auto mode.", flush=True)
    initial = {"do": "jam"} if args.failed else None
    with Sim("agent", port=args.port, arms=L.ARM_COUNT, record=args.record, viewer=args.viewer, initial=initial) as sim:
        start_dashboard(sim.port)
        return asyncio.run(run(sim, args.openai, args.picture))


if __name__ == "__main__":
    sys.exit(not main())
