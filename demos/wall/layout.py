"""Every measurement of the wall table. Metres, in the arm's base frame: +X forward, +Y left, table at Z=0."""
import math

SIZE = 0.025                        # edge of the block
MASS = 0.010                        # about right for wood: weigh a real one
PAN_X = 0.0388                      # shoulder pan axis, ahead of the base origin

BLOCK = (0.165, 0.080)              # where the block starts, left of the wall
GOAL = (0.165, -0.080)              # middle of the goal square, right of the wall
GOAL_SIZE = 0.07
CLOSE = 0.020                       # a block this close to the middle, in x and in y, is inside the square
TABLE_TOLERANCE = 0.002             # allowed height error when scoring a released block

# The wall is a black power bank, 60 x 90 x 20 mm, standing on its long edge and pointing away from the arm.
WALL_NEAR = 0.120                   # from the arm's base origin to the nearest end of the wall
WALL_LENGTH, WALL_THICK, WALL_HEIGHT = 0.090, 0.020, 0.060      # along X, Y and Z
WALL_X = WALL_NEAR + WALL_LENGTH / 2        # its middle; it stands at Y=0

# Start above the empty side of the table. The default folded gripper straddles the wall.
START_PAN = -math.radians(85)
START_JOINTS = {"shoulder_pan": START_PAN, "shoulder_lift": -0.8, "elbow_flex": -0.3, "wrist_flex": 1.0}
VIEWER_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
# Open approach pose sampled before a control pick, for the viewer before measurements arrive.
VIEWER_PREVIEW = (-.670913, -.574277, .385199, 1.600536, -1.513712, .455456)

GRIP_UP = 0.010                     # grip this far above the block's middle: any lower and the fingertips hit the table

# Cameras: position, look-at point, image up, vertical field of view (degrees), width, height
CAMERAS = {
    "overhead": ((0.30, 0, 0.95), (0.30, 0, 0), (1, 0, 0), 50, 960, 720),
    "side": ((-0.12, 0, 0.72), (0.165, 0, 0.04), (0, 0, 1), 40, 1280, 720),  # left and right as seen by the arm
}


def facing(x, y):
    """Heading of a block at (x, y) turned square to the arm, so the jaws can close on it without tilting."""
    return math.atan2(y, x - PAN_X)
