"""MuJoCo shortcuts for the live scene. Camera selection never moves an arm."""
import mujoco

class Preview:
    def __init__(self, model, wrist):
        self.cameras = {ord("O"): model.camera("overhead").id, ord("V"): model.camera(wrist).id}
        self.request = None

    def on_key(self, key):
        # MuJoCo invokes this on the GUI thread. Apply changes in update().
        if key in self.cameras:
            self.request = self.cameras[key]

    def update(self, viewer):
        if self.request is None:
            return
        target, self.request = self.request, None
        with viewer.lock():
            cam = viewer.cam
            if cam.type == mujoco.mjtCamera.mjCAMERA_FIXED and cam.fixedcamid == target:
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            else:
                cam.fixedcamid = target
                cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
