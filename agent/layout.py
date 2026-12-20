"""Read config.toml once per launch. Internally use metres and radians in the active arm's frame."""
import json
import math
import os
import tomllib
from pathlib import Path

from so101.ik import JOINTS

CONFIG = Path(__file__).resolve().parents[1] / "config.toml"
with CONFIG.open("rb") as f:
    _scene = tomllib.load(f)

# Browser overrides belong to one simulator process and its MuJoCo child.
for section, fields in json.loads(os.environ.get("TABLE19_SIM_SETTINGS", "{}")).items():
    _scene[section].update(fields)


def _number(section, key, *, positive=False):
    value = _scene.get(section, {}).get(key)
    if type(value) not in (int, float) or not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"{CONFIG}: invalid {section}.{key}")
    return value


def _arm(value):
    if type(value) is not int or value not in (1, 2):
        raise ValueError(f"{CONFIG}: arm numbers must be 1 or 2")
    return value


AGENT_MODE = _scene["agent"].get("mode", "openai")
if AGENT_MODE not in ("openai", "auto", "local"):
    raise ValueError(f"{CONFIG}: agent.mode must be openai, auto or local")
AGENT_MODEL = _scene["agent"]["model"]
if not isinstance(AGENT_MODEL, str) or not AGENT_MODEL.strip():
    raise ValueError(f"{CONFIG}: agent.model must be a non-empty model name")
AGENT_TIMEOUT = _number("agent", "timeout_seconds", positive=True)

DUAL = os.getenv("TABLE19_DUAL") == "1"
ACTIVE_ARM = 1 if DUAL else _arm(_scene["robot"]["active_arm"])
FAULT_ARM = _arm(_scene["failure"].get("arm", ACTIVE_ARM))
ARM_COUNT = 2  # Both wrist cameras stay available regardless of the working arm.
FAULT_MOTOR = _scene["failure"]["motor"]
if FAULT_MOTOR not in (*JOINTS, "gripper"):
    raise ValueError(f"{CONFIG}: invalid failure.motor, choose from {', '.join([*JOINTS, 'gripper'])}")

# The two bases face each other. The same transform takes world coordinates back to arm 2.
with (CONFIG.parent / "sim/pair.toml").open("rb") as f:
    BASE_SPACING = tomllib.load(f)["base_poses"]["right"]["position_meters"][0]


def to_world(point):
    x, y, *rest = point
    if ACTIVE_ARM == 2:
        return (BASE_SPACING - x, -y, *rest)
    return tuple(point)


SIZE = _number("cube", "size_mm", positive=True) / 1000
MASS = _number("cube", "mass_g", positive=True) / 1000
PAN_X = 0.0388                      # shoulder pan axis, ahead of the base origin
TABLE_CENTRE = (BASE_SPACING / 2, 0, -.02)
TABLE_HALF = (.60, .46, .02)

BLOCK = (_number("cube", "x_mm") / 1000, _number("cube", "y_mm") / 1000)
GOAL = (_number("goal", "x_mm") / 1000, _number("goal", "y_mm") / 1000)
GOAL_SIZE = _number("goal", "size_mm", positive=True) / 1000
CLOSE = (GOAL_SIZE - SIZE) / 2 - .0025
if CLOSE <= 0:
    raise ValueError(f"{CONFIG}: leave more than 5 mm between goal size and cube size")
TABLE_TOLERANCE = 0.002             # allowed height error when scoring a released block
VIEW_CENTRE = (0.225, 0.0)          # centre of the square sent to the vision agent
VIEW_WIDTH = 0.360                  # table width in that crop
VISION_TOLERANCE = 0.018            # maximum error before asking for another observation
MIN_PUSH = 0.004
TURN_CLEARANCE = 0.035              # space beyond the wall for the hand to turn

WALL_NEAR = _number("wall", "near_x_mm", positive=True) / 1000
WALL_LENGTH = _number("wall", "length_mm", positive=True) / 1000
WALL_THICK = _number("wall", "thickness_mm", positive=True) / 1000
WALL_HEIGHT = _number("wall", "height_mm", positive=True) / 1000
WALL_X = WALL_NEAR + WALL_LENGTH / 2
WALL_Y = _number("wall", "y_mm") / 1000
WALL = (WALL_X, WALL_Y)
TURN_X = WALL_NEAR + WALL_LENGTH + TURN_CLEARANCE
CARRY = WALL_HEIGHT + .025
if DUAL:
    BLOCK = (BASE_SPACING/2, _number("collaboration", "cube_y_mm") / 1000)
    GOAL = (BASE_SPACING/2, _number("collaboration", "goal_y_mm") / 1000)
    CARRY = _number("collaboration", "lift_mm", positive=True) / 1000
    VIEW_CENTRE = (BASE_SPACING/2, 0.)
    if max(abs(BLOCK[1]), abs(GOAL[1])) > .075 or not .020 <= CARRY <= .040:
        raise ValueError("Use Y within ±75 mm and lift between 20 and 40 mm for both arms.")
    if abs(BLOCK[1]-GOAL[1]) <= (SIZE+GOAL_SIZE)/2:
        raise ValueError("Separate the cooperative pickup and target.")
    DUAL_PITCH = math.radians(76)
    TIP_HEIGHT = .024
    FINGER_SIDE = .0085
    COMPRESSION = .003
    SEPARATION = .021

for name, centre, radius in (("cube", BLOCK, SIZE / math.sqrt(2)), ("goal", GOAL, GOAL_SIZE / 2)):
    if not DUAL and abs(centre[0] - WALL_X) < WALL_LENGTH / 2 + radius and abs(centre[1] - WALL_Y) < WALL_THICK / 2 + radius:
        raise ValueError(f"{CONFIG}: {name} overlaps the wall or has insufficient clearance")
    if max(abs(a - b) for a, b in zip(centre, VIEW_CENTRE)) + radius > VIEW_WIDTH / 2:
        raise ValueError(f"{CONFIG}: {name} is outside the overhead camera crop")
if not DUAL and (WALL_NEAR < VIEW_CENTRE[0] - VIEW_WIDTH / 2 or TURN_X > VIEW_CENTRE[0] + VIEW_WIDTH / 2
        or abs(WALL_Y) + WALL_THICK / 2 > VIEW_WIDTH / 2):
    raise ValueError(f"{CONFIG}: wall or turning point outside the overhead camera crop")

# Start above the empty side of the table. The default folded gripper straddles the wall.
OPEN, CLOSED = 0.46, 0.0            # jaw angles in radians
START_JOINTS = {name: math.radians(_number("home_degrees", name)) for name in JOINTS}
START_JOINTS["gripper"] = OPEN
if DUAL:
    START_JOINTS = dict(zip(JOINTS, (0., 0., .05, 1.33, 1.62)), gripper=CLOSED)

GRIP_UP = 0.010                     # grip this far above the block's middle: any lower and the fingertips hit the table

# Cameras: position, look-at point, image up, vertical field of view (degrees), width, height
CAMERAS = {
    "overhead": ((0.30, 0, 0.95), (0.30, 0, 0), (1, 0, 0), 50, 960, 720),
    "side": ((-0.12, 0, 0.72), (0.165, 0, 0.04), (0, 0, 1), 40, 1280, 720),  # left and right as seen by the arm
}
if DUAL:
    CAMERAS["side"] = ((.47, -.75, .42), (.30, 0, .10), (0, 0, 1), 42, 1280, 720)


def facing(x, y):
    """Heading of a block at (x, y) turned square to the arm, so the jaws can close on it without tilting."""
    return math.atan2(y, x - PAN_X)
