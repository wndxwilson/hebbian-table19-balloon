"""Every measurement of the wall table. Metres, in the arm's base frame: +X forward, +Y left, table at Z=0."""
SIZE = 0.025                        # edge of the block
MASS = 0.010                        # about right for wood: weigh a real one
PAN_X = 0.0388                      # shoulder pan axis, ahead of the base origin

BLOCK = (0.170, 0.0)                # where the block starts, between the arm and the wall
GOAL = (0.320, 0.0)                 # middle of the goal square, beyond the wall
GOAL_SIZE = 0.07
CLOSE = 0.020                       # a block this close to the middle, in x and in y, is inside the square

WALL_X, WALL_LENGTH = 0.250, 0.15   # the wall runs left to right, open at both ends
WALL_THICK, WALL_HEIGHT = 0.012, 0.05

GRIP_UP = 0.010                     # grip this far above the block's middle: any lower and the fingertips hit the table

# Cameras: position, look-at point, image up, vertical field of view (degrees), width, height
CAMERAS = {
    "overhead": ((0.30, 0, 0.95), (0.30, 0, 0), (1, 0, 0), 50, 960, 720),
    "side": ((0.42, -0.62, 0.50), (0.20, 0, 0.04), (0, 0, 1), 40, 1280, 720),
}
