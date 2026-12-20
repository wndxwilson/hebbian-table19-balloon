"""Supervised Arm 1 checks, picks and closed-jaw pushes."""
import asyncio
import time

import mujoco
import numpy as np

from so101.ik import JOINTS
from so101.model import arm_model
from so101.robot import GRIPPER_SPAN, MotionFailed, live_gripper
from website import server
from . import layout as L
from .live import assess
from .monitor import HELD, DRIFT
from .planner import push_route
from .skills import Skills
from .table import locate, unchanged

CROP = server.SETTINGS["live_cameras"]["usb_crop"]
WRIST = server.SETTINGS["live_cameras"]["arm1"]
ROBOT = server.SETTINGS["physical"]["robot_id"]


def observation(*, need_model=True):
    pair = server.live_pair()
    for key, check in server.readiness(pair).items():
        if not check["ok"] and (need_model or key != "openai"):
            raise ValueError(f"{key} · {check['detail']}")
    if not server.latest or server.latest["mode"] != "holding":
        raise ValueError("Arm 1 must be enabled by the operator and holding.")
    return pair[0]


class Home:
    """Return to a measured Arm 1 joint pose without changing the jaw opening."""
    def __init__(self, say, saved):
        self.say, self.saved = say, saved
        self.robot = None

    @staticmethod
    def pose(values):
        joints = np.asarray(values, dtype=float)
        if joints.shape != (5,) or not np.isfinite(joints).all():
            raise MotionFailed("No valid home pose. Use Set home while Arm 1 is holding.")
        return joints.copy()

    async def plan(self):
        observation(need_model=False)
        state = server.latest
        self.start = self.pose(state["angles"])
        self.jaw = state["opening"]
        self.target = self.pose(state["rest"] if self.saved is None else self.saved)
        label = "RUA enable pose" if self.saved is None else "saved dashboard pose"
        angles = ", ".join(f"{a:.1f}°" for a in np.degrees(self.target))
        self.say(f"Home · {label} · {angles}. Clear the entire return path first.")

    async def watch(self):
        while True:
            _, jaw, _, _ = await self.robot.gripper_feedback(running=True)
            if abs(jaw-self.jaw) > .02 or server.live_pair() is None:
                raise MotionFailed("Jaw moved or cameras lost during Home.")
            await asyncio.sleep(.08)

    async def execute(self):
        observation(need_model=False)
        async with live_gripper(ROBOT, wrist=WRIST, home=True) as robot:
            self.robot = robot
            observation(need_model=False)
            stamp, jaw, start, rev = await robot.gripper_feedback()
            if self.saved is None:
                rest = self.pose(server.latest["rest"])
                if not np.allclose(rest, self.target, atol=.001):
                    raise MotionFailed("RUA home changed. Review Home again.")
            if max(abs(start-self.start)) > .015 or abs(jaw-self.jaw) > .01:
                raise MotionFailed("Arm changed since review. Review Home again.")
            if max(abs(start-self.target)) > .015:
                robot.q = start
                self.say("RUA · returning Arm 1 home at up to 0.18 rad/s. Jaws unchanged.")
                async with asyncio.TaskGroup() as tasks:
                    guard = tasks.create_task(self.watch())
                    await robot.move(self.target, speed=.18, accel=.35, purpose="Arm 1 home", revision=rev)
                    guard.cancel()
            await asyncio.sleep(.2)
            end, jaw, measured, _ = await robot.gripper_feedback()
            if end <= stamp or max(abs(measured-self.target)) > .03 or abs(jaw-self.jaw) > .02:
                raise MotionFailed("Home position could not be verified.")
        self.robot = None
        self.say("Arm 1 home · verified by joint feedback.")


class WristCheck:
    """One slow wrist roll in free space. No Cartesian or gripper commands."""
    index = JOINTS.index("wrist_roll")

    def __init__(self, say):
        self.say = say
        self.robot = None

    def check_path(self, start, goal, jaw):
        model, data = self.model, self.data
        joints = [model.joint(name).id for name in JOINTS]
        low, high = model.jnt_range[joints].T
        # The wrist, jaws and camera must be above the entire object height.
        hand = np.isin(model.geom_bodyid, [model.body(name).id for name in (
            "gripper_link", "moving_jaw_so101_v1_link", "wrist_camera_mount_link", "wrist_camera_board_link")])
        centres, extents = np.split(model.geom_aabb[hand], 2, axis=1)
        data.joint("gripper").qpos[0] = jaw * GRIPPER_SPAN
        for q in np.linspace(start, goal, 9):
            if not (np.all(q > low + .02) and np.all(q < high - .02)):
                raise MotionFailed("Joint too close to its limit.")
            data.qpos[model.jnt_qposadr[joints]] = q
            mujoco.mj_fwdPosition(model, data)
            z = data.geom_xmat[hand, 6:9]
            bottom = data.geom_xpos[hand, 2] + (centres*z - extents*abs(z)).sum(axis=1)
            if data.ncon or not np.all(bottom > max(L.WALL_HEIGHT, L.SIZE) + .03):
                raise MotionFailed("Wrist check blocked. Insufficient modelled clearance.")

    async def plan(self):
        observation(need_model=False)
        state = server.latest
        self.start = np.asarray(state["angles"], dtype=float)
        self.jaw = state["opening"]
        if self.start.shape != (5,) or not np.isfinite(self.start).all() or not 0 <= self.jaw <= 1:
            raise MotionFailed("Invalid starting feedback.")
        self.target = self.start.copy()
        angle = self.start[self.index]
        self.target[self.index] += np.radians(-3 if angle > 0 else 3)
        try:
            self.model = await asyncio.to_thread(arm_model)
        except SystemExit as error:
            raise MotionFailed(str(error)) from error
        self.data = mujoco.MjData(self.model)
        self.check_path(self.start, self.target, self.jaw)
        self.say(f"Wrist roll only · {np.degrees(angle):.1f}° to {np.degrees(self.target[self.index]):.1f}°. "
                 "Check empty jaws and clear space around the wrist, camera and cable.")

    async def watch(self, start, jaw):
        while True:
            _, opening, joints, _ = await self.robot.gripper_feedback(running=True)
            if (server.live_pair() is None or abs(opening-jaw) > .02
                    or max(abs(joints[:4]-start[:4])) > .025
                    or abs(joints[self.index]-start[self.index]) > np.radians(4)):
                raise MotionFailed("Camera lost or unexpected movement during wrist check.")
            await asyncio.sleep(.08)

    async def execute(self):
        async with live_gripper(ROBOT, wrist=WRIST) as robot:
            self.robot = robot
            stamp, _, q, _ = await robot.gripper_feedback()
            await asyncio.sleep(.15)
            observation(need_model=False)
            now, jaw, start, rev = await robot.gripper_feedback()
            if (now <= stamp or abs(jaw-self.jaw) > .01 or max(abs(q-start)) > .005
                    or max(abs(start-self.start)) > .005):
                raise MotionFailed("Arm changed since review. Check again.")
            robot.q = start
            goal = start.copy()
            goal[self.index] += self.target[self.index] - self.start[self.index]
            self.check_path(start, goal, jaw)
            self.say("RUA · rolling the wrist once at up to 0.06 rad/s.")
            async with asyncio.timeout(6), asyncio.TaskGroup() as tasks:
                guard = tasks.create_task(self.watch(start, jaw))
                await robot.move(goal, speed=.06, accel=.15, purpose="wrist check", revision=rev)
                guard.cancel()
            await asyncio.sleep(.2)
            end, opening, measured, _ = await robot.gripper_feedback()
            if end <= now or max(abs(measured-goal)) > .018 or abs(opening-jaw) > .02:
                raise MotionFailed("Wrist check could not be verified.")
        self.robot = None
        self.say(f"Measured wrist roll {np.degrees(measured[self.index]):.1f}°. Check the wrist view.")


def route(scene, joints, jaw):
    if np.linalg.norm(scene.cube - scene.goal) < L.SIZE:
        raise ValueError("Cube already near the marker. Check the camera.")
    skills = Skills(None, speed=.3, wall=scene.wall, wall_half=scene.half)
    poses = skills.pick_poses((*scene.cube, scene.yaw), scene.goal)
    if not poses:
        raise ValueError("No reachable collision-free pick and place.")
    a, b = poses
    for opening in np.linspace(jaw, L.OPEN, 12):
        for contact in skills.contacts(joints, opening):
            if contact.dist < 0:
                if skills.wall in (contact.geom1, contact.geom2):
                    raise ValueError("Starting gripper overlaps the configured wall. Check the wall position and start with the hand clear.")
                raise ValueError("No clearance to open the gripper at the starting pose.")
    if not skills.clear_path([joints, a[0]], L.OPEN) or not skills.clear_path([b[2], b[1], b[0]], L.OPEN):
        raise ValueError("Approach or retreat obstructed. Check the starting pose.")
    for q in (a[2], b[2]):
        for opening in np.linspace(0, L.OPEN, 12):
            if any(c.dist < 0 for c in skills.contacts(q, opening)):
                raise ValueError("Gripper sweep obstructed.")
    # Check the carried cube as well as the arm along the transfer.
    for first, last in [(a[2], a[0]), (a[0], b[0]), (b[0], b[2])]:
        for q in np.linspace(first, last, 80):
            p, _ = skills.ik.fk(q, L.SIZE/2)
            if (np.all(abs(p[:2] - scene.wall) < np.array(scene.half[:2]) + L.SIZE*.75)
                    and p[2] < L.WALL_HEIGHT + L.SIZE + L.GRIP_UP + .005):
                raise ValueError("Insufficient clearance for the carried cube.")
    return skills, poses


class Pick:
    def __init__(self, say, *, push=False):
        self.say = say
        self.push = push
        self.robot = None
        self.held = None
        self.last_views = None

    async def plan(self):
        views = observation()
        self.start = np.array(server.latest["angles"])
        self.jaw = server.latest["opening"] * GRIPPER_SPAN
        if self.push:
            self.check_closed(self.jaw)
            self.say("Arm 1 · closed-jaw push. Gripper commands are locked out.")
        elif self.jaw <= DRIFT:
            self.say("Jaws closed. Pick & place will open the empty gripper before approach.")
        self.say("Astra · looking at Arm 1's wrist and the overhead camera.")
        feedback = "The operator started the task. No movement yet."
        first = "push_around" if self.push else "approach"
        while True:
            views = await self.decide(views, first, feedback)
            try:
                self.scene = await asyncio.to_thread(locate, views["overhead"], CROP)
                break
            except ValueError as error:
                feedback = f"No movement. Table measurement · {error}"
                self.say(feedback)
                views = await self.next_views()
        cube, goal = self.scene.cube * 1000, self.scene.goal * 1000
        self.say(f"Cube to green centre · approximately {np.linalg.norm(goal - cube):.0f} mm across the table.")
        self.say(f"Arm frame · cube ({cube[0]:.0f}, {cube[1]:.0f}) mm → goal ({goal[0]:.0f}, {goal[1]:.0f}) mm")
        if self.push:
            self.goal = self.scene.goal.copy()
            self.skills = await asyncio.to_thread(Skills, self, speed=.3, wall=self.scene.wall, wall_half=self.scene.half)
            await self.plan_push(self.start, self.jaw)
        else:
            self.skills, self.poses = await asyncio.to_thread(route, self.scene, self.start, self.jaw)
            self.skills.robot = self
        self.say("Path checked. Rechecking the scene before movement.")

    async def next_views(self):
        after = time.time()
        for _ in range(20):
            await asyncio.sleep(.1)
            if server.live_pair(after=after):
                return observation()
        raise MotionFailed("Waiting for fresh wrist and overhead images timed out.")

    async def decide(self, views, skill, feedback):
        """The agent can execute the available skill, look again or end the task."""
        while True:
            self.last_views = (time.time(), views)
            result = await assess(server.SETTINGS["agent"], views, state=server.latest or {},
                                  available=[skill], feedback=feedback, physical=True)
            action = result["skill"]
            self.say("Wrist · " + result["wrist"])
            self.say("Overhead · " + result["overhead"])
            self.say("Astra · " + action.replace("_", " ") + " · " + result["reason"])
            if result["obstruction"] or action in ("stop", "done"):
                raise MotionFailed("No further motion · " + result["reason"])
            if action == skill:
                if action == "carry_place":
                    if (self.held is None or result["wrist_grip"] != "held"
                            or result["cube_state"] not in ("lifted", "occluded")):
                        raise MotionFailed("Grip unconfirmed. Holding before transfer.")
                elif result["wrist_grip"] != "empty":
                    raise MotionFailed("Expected empty jaws before " + action.replace("_", " ") + ".")
                return views
            if action != "observe":
                raise MotionFailed(f"Skill {action} is unavailable from this pose.")
            self.say("Holding position for fresh images.")
            views = await self.next_views()

    def check_closed(self, jaw):
        if self.push and not 0 <= jaw <= DRIFT:
            raise MotionFailed("Locked gripper push requires closed jaws. No gripper command sent.")

    async def plan_push(self, start, jaw):
        self.check_closed(jaw)
        # Include the wall's visual uncertainty and the cube's diagonal when turning.
        margin = self.scene.half[1] - L.WALL_THICK/2 + L.SIZE / np.sqrt(2)
        path, poses = await asyncio.to_thread(
            push_route, self.scene.cube, lambda a, b: self.skills.push_poses(a, b, jaw),
            goal=self.goal, margin=margin)
        if not path or not self.skills.clear_path([start, poses[0]], jaw):
            raise MotionFailed("No clear push route from this pose.")
        self.poses = poses
        self.target = np.array(path[0])
        self.say(f"Next push toward ({self.target[0]*1000:.0f}, {self.target[1]*1000:.0f}) mm.")

    async def feedback(self):
        _, jaw, q, rev = await self.robot.gripper_feedback()
        self.check_closed(jaw * GRIPPER_SPAN)
        if np.max(abs(q - self.robot.q)) > .045:
            raise MotionFailed("Arm position changed.")
        if self.held is not None and abs(jaw*GRIPPER_SPAN - self.held) > DRIFT:
            raise MotionFailed("Grip changed.")
        return jaw*GRIPPER_SPAN, q, rev

    async def move(self, *targets, speed, purpose, jaws=None):
        # Open separately so the sweep and feedback are checked before travel.
        if jaws is not None:
            await self.gripper(jaws)
        jaw, q, rev = await self.feedback()
        if not self.skills.clear_path([q, *targets], jaw):
            raise MotionFailed("Path obstructed.")
        self.say("RUA · " + purpose)
        await self.robot.move(*targets, speed=min(speed, .3), accel=.55, purpose=purpose, revision=rev)
        await self.feedback()

    async def gripper(self, angle, **options):
        if self.push:
            raise MotionFailed("Gripper commands are locked out during push.")
        jaw, _, rev = await self.feedback()
        if angle == L.OPEN and abs(jaw - angle) < .025:
            return
        self.say("RUA · opening jaws" if angle == L.OPEN else "RUA · gripping cube")
        self.held = None
        await self.robot.gripper(angle, speed=.35, revision=rev)
        actual, _, _ = await self.feedback()
        if angle == L.CLOSED:
            if not HELD[0] < actual < HELD[1]:
                raise MotionFailed("Grip not confirmed. Stopping before lift.")
            self.held = actual
            self.say("Jaw opening matches a possible grip. Checking visually after lift.")
        elif abs(actual - angle) > .05:
            raise MotionFailed(f"Jaws did not reach the open position ({actual:.2f} rad measured, {angle:.2f} rad requested).")

    async def watch(self):
        while True:
            _, jaw, _, _ = await self.robot.gripper_feedback(running=True)
            self.check_closed(jaw * GRIPPER_SPAN)
            if self.held is not None and abs(jaw*GRIPPER_SPAN - self.held) > DRIFT:
                raise MotionFailed("Grip changed during transfer.")
            if server.live_pair() is None:
                raise MotionFailed("Lost camera pair.")
            await asyncio.sleep(.1)

    async def push_to_goal(self):
        for step in range(1, 7):
            self.say(f"Arm 1 · push {step}")
            await self.skills.push(self.poses)
            after = time.time()
            self.say("Checking cube position after push.")
            for _ in range(5):
                await asyncio.sleep(.35)
                pair = server.live_pair(after=after)
                if pair is None:
                    continue
                views = pair[0]
                try:
                    scene = await asyncio.to_thread(locate, views["overhead"], CROP, self.scene)
                    break
                except ValueError:
                    after = time.time()
            else:
                raise MotionFailed("Could not confirm the cube position after pushing.")
            if np.linalg.norm(scene.goal - self.goal) > .005:
                raise MotionFailed("Green patch moved during push.")
            distance = np.linalg.norm(scene.cube - self.goal)
            self.say(f"Camera · cube is {distance*1000:.0f} mm from the green centre.")
            if distance <= .012:
                return
            if step == 6:
                raise MotionFailed("Push limit reached before placement.")
            before = np.linalg.norm(self.scene.cube - self.target)
            if before - np.linalg.norm(scene.cube - self.target) < L.MIN_PUSH:
                raise MotionFailed("Cube did not advance toward the push target.")
            self.scene = scene
            jaw, joints, _ = await self.feedback()
            await self.decide(views, "push_around", f"Push {step} completed. {distance*1000:.0f} mm to target.")
            await self.plan_push(joints, jaw)
            fresh = observation()
            unchanged(scene, await asyncio.to_thread(locate, fresh["overhead"], CROP, scene))

    async def execute(self):
        self.say("Opening recorded RUA session and checking the scene again.")
        async with live_gripper(ROBOT, wrist=WRIST, push=self.push) as robot:
            self.robot = robot
            robot.q = self.start
            fresh = observation()
            unchanged(self.scene, await asyncio.to_thread(locate, fresh["overhead"], CROP, self.scene))
            jaw, joints, _ = await self.feedback()
            if abs(jaw - self.jaw) > .04 or np.max(abs(joints - self.start)) > .015:
                raise MotionFailed("Starting pose changed. Inspect the arm.")
            async with asyncio.TaskGroup() as tasks:
                guard = tasks.create_task(self.watch())
                if self.push:
                    await self.push_to_goal()
                else:
                    here, there = self.poses
                    await self.skills.approach(here)
                    await self.decide(await self.next_views(), "grasp_lift", "Approach complete. Check alignment before descent.")
                    await self.skills.grasp(here)
                    await self.skills.lift(here)
                    await self.decide(await self.next_views(), "carry_place", "Lift attempted. Check if the cube is held.")
                    await self.feedback()
                    await self.skills.carry(there)
                    await self.skills.let_go(there)
                guard.cancel()
        self.robot = None
        if self.push:
            self.say("Camera confirms the yellow cube at the green patch.")
            return
        self.say("Motion ended. Checking the camera for placement.")
        after = time.time()
        for _ in range(4):
            await asyncio.sleep(.45)
            usb = server.overhead.closest(time.time())
            if not usb or usb["at"] <= after:
                continue
            after = usb["at"]
            try:
                final = await asyncio.to_thread(locate, usb["image"], CROP, self.scene)
            except ValueError:
                continue
            if (np.linalg.norm(final.cube - self.scene.goal) <= .012
                    and np.linalg.norm(final.goal - self.scene.goal) <= .005):
                self.say("Camera confirms the yellow cube at the green patch.")
                return
        raise ValueError("Placement unconfirmed. Inspect the table.")
