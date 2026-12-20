"""Observe, choose one feasible skill, execute it through RUA and look again."""
import asyncio
import json
import time

from openai import APIError

from so101.robot import Interrupted, MotionFailed

from . import decision, layout as L
from .eyes import confirm_scene, find_block
from .monitor import abilities, holding, watch_grip
from .planner import available_skills, choose, push_route, push_target
from .skills import Skills

MAX_MOVES = 12
MAX_OBSERVATIONS = 3


class Orchestrator:
    def __init__(self, rua, work, monitor, client=None, require_agent=False):
        self.rua, self.robot = rua, rua.robots[L.ACTIVE_ARM - 1]
        self.client, self.require_agent = client, require_agent
        self.skills = Skills(self.robot)
        self.status = work / "status.json"
        self.monitor = monitor
        self.began = time.monotonic()
        self.log, self.used = [], []
        self.feedback = "First observation."

    def say(self, text):
        line = f"{time.monotonic() - self.began:5.1f}s  {text}"
        print(line, flush=True)
        self.log.append(line)
        source = "OpenAI" if self.client else "Local planner"
        self.monitor.state.update(log=self.log, source=source)
        self.monitor.save()
        title = "Two-arm lift" if L.DUAL else "Red cube to green square"
        self.status.write_text(json.dumps({"headline": f"{source} | {title}", "log": self.log}))

    def reject_scene(self, reason):
        self.feedback = f"Scene rejected: {reason}. Recheck the object centres in the new overhead view."

    async def observe(self, jaw, available):
        if self.client:
            try:
                async with asyncio.timeout(5):
                    views = decision.encode_views(await self.rua.image("planning"))
            except Exception as error:
                raise MotionFailed(f"overhead and wrist capture failed ({type(error).__name__})") from error
            self.monitor.observation(views)
            started = time.monotonic()
            try:
                choice = await decision.decide(self.client, views, jaw, available, self.feedback)
            except (APIError, TimeoutError, ValueError) as error:
                self.say(f"OpenAI unavailable ({type(error).__name__})")
                if self.require_agent:
                    raise MotionFailed("OpenAI mode requires a model decision") from error
                self.client = None
                self.say("offline fallback: local camera and planner for this run")
            else:
                if choice is None or choice.skill == "stop":
                    raise MotionFailed(choice.reason if choice else "no usable OpenAI response")
                elapsed = time.monotonic() - started
                self.say(f"OpenAI chose {choice.skill} in {elapsed:.2f}s: {choice.reason}")
                if choice.skill == "observe":
                    self.feedback = "New view requested. Locate the cube, wall and goal again."
                    return None, "observe"
                # The scene could have changed during the network round trip.
                fresh = await self.rua.image("overhead")
                return confirm_scene(fresh, choice, reject=self.reject_scene), choice.skill
        return find_block(await self.rua.image("overhead"), reject=self.reject_scene), None

    def plan(self, block, skill, capabilities):
        """Local planning may reject a model choice, but cannot silently substitute a different one."""
        if skill is None:
            skill = choose(capabilities)
        elif skill not in available_skills(capabilities):
            return None
        if skill == "push":
            _, poses = push_route(block, lambda a, b: self.skills.push_poses(a, b, L.CLOSED))
            return ("local_push", poses) if poses else None
        if skill == "pick_and_place":
            poses = self.skills.pick_poses(block, L.GOAL)
            return ("pick_and_place", poses) if poses else None
        target = push_target(skill, block)
        poses = self.skills.push_poses(block, target, L.CLOSED) if target else None
        return (skill, poses) if poses else None

    async def execute(self, skill, poses):
        self.say(f"RUA executing {skill}")
        self.used.append(skill)
        if skill != "pick_and_place":
            # An open, working gripper can also push. Never command jaws already shut.
            if "grip" in abilities(await self.robot.opening()):
                await self.robot.gripper(L.CLOSED)
            if abilities(await self.robot.opening()) != {"push"}:
                raise MotionFailed("cannot confirm closed fingers for pushing")
            await self.skills.push(poses)
            return
        here, there = poses
        await self.skills.pick(here)
        if not await holding(self.robot):
            raise MotionFailed("the jaws closed on nothing")
        async with watch_grip(self.robot):
            await self.skills.lift(here)
            await self.skills.carry(there)
        await self.skills.let_go(there)

    async def step(self):
        """Return True only on a camera-confirmed goal, False after one motion."""
        # A released cube can be hidden under the hand. Park after motion, never between retries.
        await self.skills.out_of_view()
        for _ in range(MAX_OBSERVATIONS):
            jaw = await self.robot.opening()
            capabilities = abilities(jaw)
            available = available_skills(capabilities)
            if not available:
                raise MotionFailed("could not confirm an open or closed gripper")
            self.say(f"jaw {jaw:.2f} rad, available: {', '.join(sorted(available))}")
            block, skill = await self.observe(jaw, available)
            if block is None:
                self.say(self.feedback)
                continue
            if max(abs(block[i] - L.GOAL[i]) for i in (0, 1)) < L.CLOSE:
                self.say("DONE: the camera sees the cube in the goal")
                return True
            elif len(self.used) >= MAX_MOVES:
                raise MotionFailed("motion limit reached")
            else:
                self.say(f"cube centre: {block[0]*1000:.0f}, {block[1]*1000:.0f} mm")
                plan = await asyncio.to_thread(self.plan, block, skill, capabilities)
                if plan:
                    if abilities(await self.robot.opening()) != capabilities:
                        raise MotionFailed("gripper state changed during planning")
                    await self.execute(*plan)
                    self.feedback = f"Last skill: {plan[0]}. Reassess the new image."
                    return False
                if skill is None:
                    raise MotionFailed("no reachable local plan")
                self.feedback = f"{skill} rejected. Cube is outside the goal. Choose a safe available skill."
            self.say(self.feedback)
        raise MotionFailed("no confirmed safe action after three observations")

    async def run(self):
        self.say(f"arm {L.ACTIVE_ARM}: move the red cube into the green square")
        try:
            while not await self.step():
                pass
            return True
        except (Interrupted, MotionFailed) as error:
            self.say(f"STOP: {error}")
            return False
