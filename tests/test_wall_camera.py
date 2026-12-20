"""Wall camera checks using the same scene, colour mask and JPEG path as the demo."""
import asyncio

import cv2
import mujoco
import numpy as np

from demos.wall import layout as L
from demos.wall.eyes import find_block
from demos.wall.harness import publish_frame, side_camera
from demos.wall.scene import environment


def test_overhead_sees_yellow_at_start_and_goal_but_not_green():
    model = mujoco.MjModel.from_xml_string(environment())
    data = mujoco.MjData(model)
    width, height = L.CAMERAS["overhead"][4:]
    with mujoco.Renderer(model, height, width) as renderer:
        def observe():
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera="overhead")
            bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
            assert ok
            return find_block(cv2.imdecode(jpeg, cv2.IMREAD_COLOR))

        for position in (L.BLOCK, L.GOAL):
            data.joint("block").qpos[:2] = position
            found = observe()
            assert found is not None and np.allclose(found[:2], position, atol=.004)
        data.joint("block").qpos[2] = -1
        assert observe() is None


def test_side_publication_replaces_one_image(tmp_path):
    for value in (45, 180):
        publish_frame(tmp_path, np.full((90, 160, 3), value, dtype=np.uint8))
        assert [path.name for path in tmp_path.iterdir()] == ["side.jpg"]
        assert cv2.imread(str(tmp_path / "side.jpg")).mean() == value


def test_slow_side_camera_is_cancellable_and_has_no_backlog(tmp_path):
    class Camera:
        calls = 0

        async def image(self, name):
            assert name == "side"
            self.calls += 1
            await asyncio.Event().wait()

    async def check():
        camera = Camera()
        free = asyncio.Event()
        task = asyncio.create_task(side_camera(camera, tmp_path, free))
        await asyncio.sleep(0)
        assert camera.calls == 0
        free.set()
        await asyncio.sleep(.15)
        assert camera.calls == 1
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        assert task.cancelled()
        assert not (tmp_path / "side.jpg").exists()

    asyncio.run(check())
