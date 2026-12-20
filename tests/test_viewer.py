from types import SimpleNamespace

from hebbian_rua.client.contract.server_api import ArmMode, UnixNanos
from website.server import frame


def test_viewer_uses_measured_pose_only():
    arm = SimpleNamespace(arm="arm", mode=ArmMode.holding, measured_joints=[0.] * 5,
                          sampled_unix_nano=UnixNanos("1797737523324672103"),
                          gripper_opening=.3, tool=None, secret="private")
    data = frame(arm)
    assert data["sampled"] == 1797737523324
    assert data["angles"] == [0.] * 5 and data["tip"] is None
    assert "secret" not in data
    arm.measured_joints = []
    assert frame(arm) is None


def test_wrist_camera_ignores_other_views_and_rejects_stale_frames():
    import asyncio
    from unittest.mock import AsyncMock

    import pytest
    from so101.robot import wrist_frames

    client = SimpleNamespace(camera_names=AsyncMock(return_value=["overhead", "arm19_wrist"]),
                             camera_jpeg=AsyncMock(side_effect=[
                                 SimpleNamespace(jpeg=b"frame", captured_at_unix_ns=None),
                                 SimpleNamespace(jpeg=b"old", captured_at_unix_ns=1)]))

    async def check():
        frames = wrist_frames(client)
        assert await anext(frames) == b"frame"
        client.camera_jpeg.assert_awaited_once_with("arm19_wrist")
        with pytest.raises(TimeoutError):
            await anext(frames)

    asyncio.run(check())
