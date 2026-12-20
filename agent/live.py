"""Paired camera observations for the viewer and the physical controller."""
import asyncio
import os
from pathlib import Path
from typing import Literal

from openai import APIStatusError, AsyncOpenAI
from pydantic import BaseModel

from . import layout as L


GUIDE = Path(__file__).with_name("guide.md")


class WristAssessment(BaseModel):
    wrist: str
    skill: Literal["approach", "grasp_lift", "carry_place", "observe", "done", "stop"]
    wrist_grip: Literal["held", "empty", "unclear"]
    reason: str


async def assess_arm2(settings, image, *, feedback):
    """Only Arm 2's USB wrist image. Never substitute a Cloud or overhead frame."""
    async with AsyncOpenAI(max_retries=0) as client, asyncio.timeout(settings["timeout_seconds"]):
        response = await client.responses.parse(
            model=settings["model"], store=False, text_format=WristAssessment,
            instructions=GUIDE.with_name("arm2.md").read_text(encoding="utf-8"),
            input=[{"role": "user", "content": [
                {"type": "input_text", "text": f"Arm 2 wrist. Cube side {L.SIZE*1000:g} mm. {feedback}"},
                {"type": "input_image", "image_url": image, "detail": "high"},
            ]}])
    if response.status != "completed" or response.output_parsed is None:
        raise ValueError("No Arm 2 assessment returned")
    return response.output_parsed.model_dump()


class Assessment(BaseModel):
    overhead: str
    wrist: str
    skill: Literal["approach", "grasp_lift", "carry_place", "push_around", "observe", "done", "stop"]
    wrist_grip: Literal["held", "empty", "unclear"]
    cube_state: Literal["lifted", "on_table", "occluded", "unclear"]
    obstruction: bool
    reason: str


async def check_model(settings):
    """Verify the configured model without sending camera data or running inference."""
    if not os.getenv("OPENAI_API_KEY", "").strip():
        return False, "Missing OPENAI_API_KEY in .env"
    try:
        async with AsyncOpenAI(max_retries=0, timeout=5) as client:
            await client.models.retrieve(settings["model"])
    except APIStatusError as error:
        return False, {401: "Check API key", 403: "Model lookup denied", 404: "Model unavailable",
                       429: "Rate limited"}.get(error.status_code, "Model lookup failed")
    except Exception:
        return False, "Cannot reach OpenAI"
    return True, settings["model"]


async def assess(settings, views, *, state, available, feedback, physical=False):
    """One guide and the same observation format for the dashboard and the arm."""
    mode = "Start was pressed. Your skill choice can move real Arm 1." if physical else "Preview only. No movement."
    measured = {key: state.get(key) for key in ("mode", "angles", "opening", "tip")}
    context = (
        f"{mode} Available skills: {', '.join(available)}, observe, done, stop. "
        f"Cube {L.SIZE*1000:g} mm. Divider height {L.WALL_HEIGHT*1000:g} mm. Lift {L.CARRY*1000:g} mm. "
        f"Arm feedback (angles in radians, opening 0 closed to 1 open, tip in metres): {measured}. "
        f"Last result: {feedback}"
    )
    async with AsyncOpenAI(max_retries=0) as client, asyncio.timeout(settings["timeout_seconds"]):
        response = await client.responses.parse(
            model=settings["model"], store=False, instructions=GUIDE.read_text(encoding='utf-8'),
            input=[{"role": "user", "content": [
                {"type": "input_text", "text": context},
                {"type": "input_text", "text": "USB overhead camera, angled tabletop crop"},
                {"type": "input_image", "image_url": views["overhead"], "detail": "high"},
                {"type": "input_text", "text": "RUA Cloud wrist camera on Arm 1"},
                {"type": "input_image", "image_url": views["wrist"], "detail": "high"},
            ]}], text_format=Assessment)
    if response.status != "completed" or response.output_parsed is None:
        raise ValueError("No assessment returned")
    return response.output_parsed.model_dump()
