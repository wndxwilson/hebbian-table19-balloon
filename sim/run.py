"""MuJoCo stand-in for the real arm: RUA's own simulator fixture plus one demo's table.

RUA drives it exactly as it drives hardware. Only this process knows where things really
are; the demo has to find them with the cameras. The control socket is for staged trouble, resets and scoring.
"""
import argparse
import importlib
import json
import math
import os
import socket
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

if sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "third_party/rua/examples/mujoco_sim")]

import cv2  # noqa: E402
import mujoco  # noqa: E402
from arm_config import load_server_arms  # noqa: E402
from camera_server import CAMERA_SOCKET_NAME, CameraServer  # noqa: E402
from scene import build_scene, camera_snapshot, command_delay_seconds, scene_name  # noqa: E402
from settings import MujocoSettings  # noqa: E402
from sim_plant import PlantArm, serve_plants  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("work", type=Path)
ap.add_argument("--demo", required=True, help="the package whose scene.py describes the table")
ap.add_argument("--record", type=Path, help="film to this MP4")
ap.add_argument("--viewer", action="store_true")
ap.add_argument("--initial", type=json.loads, help="apply a scene command before the first frame and arm feedback")
args = ap.parse_args()
demo = importlib.import_module(f"{args.demo}.scene")

configs = load_server_arms(args.work)
env = args.work / "environment.xml"
env.write_text(demo.environment(tuple(configs)))
FILM = demo.film_camera(tuple(configs))
settings = MujocoSettings(environment=env, timestep_seconds=0.002)
model, data = build_scene(configs, settings)
scene = demo.Scene(model, data, tuple(configs))
if args.initial:
    scene.control(args.initial)
    mujoco.mj_forward(model, data)
renderers = {}
camera_state = None
viewer = None
preview = None


class DemoFinished(Exception):
    """Leave the plant loop once the harness has scored the result."""


def image(camera, size=None):
    w, h = size or (demo.CAMERAS[camera][4:] if camera in demo.CAMERAS else (640, 480))
    if (w, h) not in renderers:
        renderers[w, h] = mujoco.Renderer(model, h, w)
    r = renderers[w, h]
    r.update_scene(camera_state if camera_state is not None else camera_snapshot(model, data), camera=camera)
    return cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR)


camera_pairs = getattr(demo, "CAMERA_PAIRS", {})


def snapshot(name):
    if name in camera_pairs:
        # Both renders run inside one camera request, before the next physics step.
        first, second = camera_pairs[name]
        size = demo.CAMERAS[first][4:]
        frame = cv2.hconcat([image(first, size), image(second, size)])
    else:
        frame = image(name)
    return cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


cameras = CameraServer(args.work / CAMERA_SOCKET_NAME,
                       [*(f"{a}_wrist" for a in configs), *demo.CAMERAS, *camera_pairs], snapshot)


ctl_path = args.work / "sim.ctl.sock"
ctl_path.unlink(missing_ok=True)
ctl = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
ctl.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)      # macOS allows only 2048 bytes a message otherwise
ctl.bind(str(ctl_path))
ctl.setblocking(False)

video = None
if args.record:
    w, h = demo.CAMERAS[FILM][4:]
    args.record.parent.mkdir(parents=True, exist_ok=True)
    video = subprocess.Popen(
        ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{w}x{h}", "-r", "25",
         "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "frag_keyframe+empty_moov", str(args.record)], stdin=subprocess.PIPE)
ticks, last = 0, 0.0
poses = None
if os.environ.get("SIM_VIEWER_DATA") == "1" and hasattr(scene, "viewer_frame"):
    try:
        poses = (args.work / "poses.jsonl").open("w", buffering=1)
    except OSError as error:
        print(f"Viewer unavailable: {error}", file=sys.stderr)


def hud(img):
    """The harness's own status line, drawn over the film."""
    try:
        s = json.loads((args.work / "status.json").read_text())
    except (OSError, ValueError):
        return img
    x0, y = 24, 38
    cv2.rectangle(img, (0, 0), (470, 60 + 26 * len(s["log"][-5:])), (28, 24, 22), -1)
    cv2.putText(img, s["headline"], (x0, y), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2, cv2.LINE_AA)
    for line in s["log"][-5:]:
        y += 26
        cv2.putText(img, line[:56], (x0, y), cv2.FONT_HERSHEY_SIMPLEX, .5, (205, 205, 205), 1, cv2.LINE_AA)
    return img


def after_step():
    global ticks, last, poses, camera_state, rendering
    scene.step(data.time - last)
    last = data.time
    if not camera_worker:
        cameras.serve_pending()
    elif rendering.done():
        # Give the spectator a detached snapshot. Never queue ticks behind a slow render.
        camera_state = camera_snapshot(model, data)
        rendering = camera_worker.submit(cameras.serve_pending)
    try:
        msg, sender = ctl.recvfrom(65536)
        ctl.sendto(json.dumps(scene.control(json.loads(msg))).encode(), sender)
    except BlockingIOError:
        pass
    ticks += 1
    if poses and ticks % 2 == 0:
        try:
            poses.write(json.dumps(scene.viewer_frame(), allow_nan=False) + "\n")
        except (OSError, ValueError) as error:
            print(f"Viewer stopped: {error}", file=sys.stderr)
            poses = None
    if viewer and ticks % 2 == 0:
        if (args.work / "finished").exists():
            raise DemoFinished
        if viewer.is_running():
            if preview:
                preview.update(viewer)
            viewer.sync(state_only=True)
    if video and ticks % 2 == 0:
        video.stdin.write(hud(image(FILM)).tobytes())


arms = {}
for arm, c in configs.items():
    joints = [scene_name(arm, n) for n in c.server.joint_names]
    grip = scene_name(arm, settings.gripper_joint)
    arms[arm] = PlantArm(
        joint_names=joints, controller_joint_names=c.driven_joints, actuator_names=joints,
        gripper_joint=grip, gripper_actuator=grip,
        effort_per_newton_metre=c.simulation_model.effort_per_newton_metre(settings.rated_actuator_force),
        reported_load_percent_per_radian_of_lead=c.reported_load_percent_per_radian_of_lead,
        command_delay_seconds=command_delay_seconds(model, arm),
        step_timeout_seconds=c.sim_plant.reply_timeout_seconds)
# A continuous browser feed must not block physics or fault delivery. Create,
# use and release its OpenGL contexts on the same thread.
camera_worker = None
if poses and not args.viewer and not video:
    # Keep software rendering below the media proxy's per-image deadline.
    model.vis.quality.offsamples = 0
    model.vis.quality.shadowsize = 768
    camera_worker = ThreadPoolExecutor(max_workers=1)
    # Warm up each camera size before the first time-limited observation.
    for name in demo.CAMERAS:
        rendering = camera_worker.submit(image, name)
        rendering.result()
else:
    image(FILM)  # compile shaders before real time starts
if args.viewer:
    import mujoco.viewer

    if hasattr(demo, "make_preview"):
        preview = demo.make_preview(model)
    viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False,
                                          key_callback=preview.on_key if preview else None)
    # Start with the film's viewpoint, with a free camera so the user can orbit and zoom.
    eye, target = demo.CAMERAS[FILM][:2]
    dx, dy, dz = (b - a for a, b in zip(eye, target))
    with viewer.lock():
        viewer.cam.lookat[:] = target
        viewer.cam.distance = math.dist(eye, target)
        viewer.cam.azimuth = math.degrees(math.atan2(dy, dx))
        viewer.cam.elevation = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    viewer.sync()
print("simulated arm ready", flush=True)
try:
    serve_plants(model, data, arms, args.work, after_step=after_step)
except DemoFinished:
    while viewer.is_running():
        if preview:
            preview.update(viewer)
            viewer.sync(state_only=True)
        time.sleep(.1)
except KeyboardInterrupt:
    pass
finally:
    if poses:
        poses.close()
    if viewer:
        viewer.close()
    if camera_worker:
        rendering.result()
        for renderer in renderers.values():
            camera_worker.submit(renderer.close).result()
        camera_worker.shutdown()
    cameras.close()
    if video:
        video.stdin.close()
        video.wait()
