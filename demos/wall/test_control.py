"""Run with pixi run python -m pytest demos/wall/test_control.py. No Cloud connection."""
import asyncio
import json
import time
from http.client import HTTPConnection
from types import SimpleNamespace

import numpy as np
import pytest
from hebbian_rua.client.contract.server_api import ArmMode, JobRunCompleted, UnixNanos

from so101.robot import GRIPPER_SPAN, MotionFailed, Robot


class FakeArm:
    opening = .62
    age = 0
    stopped = False

    def __init__(self):
        self.jobs = []
        self.resume = asyncio.Event()
        self.resume.set()

    async def state(self):
        return SimpleNamespace(mode=ArmMode.holding, measured_joints=[0.] * 5, active_command=None,
                               gripper_opening=self.opening, interlocks=[], active_trip=None, fault=None,
                               sampled_unix_nano=UnixNanos(str(time.time_ns() - self.age)), revision=1)

    async def start_job(self, steps, *, purpose, expected_revision=None):
        self.jobs.extend(steps)

        async def wait():
            await self.resume.wait()
            if not self.stopped:
                self.opening = steps[-1].gripper_opening
            return SimpleNamespace(phase=JobRunCompleted())
        return SimpleNamespace(wait=wait)

    async def stop(self):
        self.stopped = True
        self.resume.set()
        return SimpleNamespace(completed=True)


def test_jaw_filter_covers_both_job_types():
    async def check():
        arm = FakeArm()
        robot = Robot(arm)
        robot.q = np.zeros(5)
        robot.locked_opening = arm.opening
        await robot.gripper(.1)
        await robot.move(np.ones(5), jaws=.1)
        robot.locked_opening = None
        await robot.gripper(.1)
        assert [job.gripper_opening for job in arm.jobs] == [.62, .62, .1 / GRIPPER_SPAN]
        arm.age = 5_000_000_000
        with pytest.raises(MotionFailed):
            await robot.gripper_feedback()
    asyncio.run(check())


def test_panel_commands_and_stop():
    from demos.wall.control import HOST, LOCK, UNLOCK, serve_page

    def send(path, token=None, origin='http://' + HOST):
        connection = HTTPConnection(HOST, timeout=4)
        try:
            headers = {'X-Control': 'gripper', 'Origin': origin, 'X-Session': token or ''}
            connection.request('GET' if path == '/status' else 'POST', path, headers=headers)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    async def check():
        arm = FakeArm()
        server = serve_page(asyncio.get_running_loop(), Robot(arm), 'simulation', 'fake')
        try:
            async def wait_for(status):
                async with asyncio.timeout(4):
                    while True:
                        code, data = await asyncio.to_thread(send, '/status')
                        assert code == 200
                        if data['status'] == status:
                            return data
                        await asyncio.sleep(.02)

            token = (await wait_for('free'))['session']
            assert (await asyncio.to_thread(send, LOCK, 'old-session'))[0] == 403
            assert (await asyncio.to_thread(send, LOCK, token, 'http://other.invalid'))[0] == 403
            assert not arm.jobs
            code, info = await asyncio.to_thread(send, LOCK, token)
            assert code == 202 and info['status'] == 'pending'
            assert (await asyncio.to_thread(send, '/close', token))[0] == 409
            assert (await wait_for('locked'))['locked_opening'] == .62
            assert (await asyncio.to_thread(send, '/close', token))[0] == 202
            assert (await wait_for('locked'))['opening'] == .62
            assert (await asyncio.to_thread(send, UNLOCK, token))[0] == 200
            assert arm.opening == .62 and len(arm.jobs) == 2
            assert (await asyncio.to_thread(send, '/close', token))[0] == 202
            assert (await wait_for('free'))['opening'] == .1 / GRIPPER_SPAN
            assert (await asyncio.to_thread(send, LOCK, token))[0] == 409
            arm.resume.clear()
            assert (await asyncio.to_thread(send, '/open', token))[0] == 202
            async with asyncio.timeout(2):
                while len(arm.jobs) < 4:
                    await asyncio.sleep(.01)
            assert (await asyncio.to_thread(send, '/stop'))[0] == 200
            assert arm.stopped
            await wait_for('stopped')
            assert (await asyncio.to_thread(send, '/open', token))[0] == 409
        finally:
            await server.close()
    asyncio.run(check())


def test_lock_drift_stops_commands():
    from demos.wall.control import LOCK, Panel

    async def check():
        arm = FakeArm()
        panel = Panel(Robot(arm), 'simulation', 'fake')
        watch = asyncio.create_task(panel.watch())
        try:
            async with asyncio.timeout(3):
                while (await panel.request('/status'))[1]['status'] == 'busy':
                    await asyncio.sleep(.01)
                assert (await panel.request(LOCK))[0] == 202
                while (await panel.request('/status'))[1]['status'] == 'pending':
                    await asyncio.sleep(.01)
                assert (await panel.request('/status'))[1]['status'] == 'locked'
                arm.opening = .25
                await watch
                assert arm.stopped and (await panel.request('/close'))[0] == 409
        finally:
            watch.cancel()
    asyncio.run(check())


def test_monitor_detects_lock_from_jaw_readings():
    from demos.wall.monitor import gripper_works

    async def check():
        arm = FakeArm()
        robot = Robot(arm)
        robot.locked_opening = arm.opening
        works, readings = await gripper_works(robot)
        assert not works and readings == [.93, .93, .93]
        robot.locked_opening = None
        assert await gripper_works(robot) == (True, [.8, .3, .8])
    asyncio.run(check())


def test_live_session_requires_recording_correct_robot_and_fresh_reading(monkeypatch):
    from contextlib import asynccontextmanager
    from unittest.mock import AsyncMock, Mock
    from so101 import robot

    arm = FakeArm()
    session = SimpleNamespace(robot_id='other', recording='recording')

    @asynccontextmanager
    async def client(robot_id):
        assert robot_id == 'chosen'
        yield SimpleNamespace(session=connect, arm=Mock(return_value=arm),
                              resolve_arm_name=AsyncMock(return_value='arm'))

    @asynccontextmanager
    async def connect(name, *, record):
        assert record
        yield session

    monkeypatch.setattr(robot, 'cloud_reader', client)

    async def check():
        for session.robot_id, session.recording, arm.age in (
            ('other', 'recording', 0), ('chosen', None, 0), ('chosen', 'recording', 5_000_000_000)
        ):
            with pytest.raises(MotionFailed):
                async with robot.live_gripper('chosen'):
                    pytest.fail('Rejected session must not reach the panel')
        arm.age = 0
        async with robot.live_gripper('chosen'):
            assert not arm.jobs
        assert arm.stopped
    asyncio.run(check())
