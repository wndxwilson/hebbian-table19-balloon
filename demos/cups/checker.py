"""Answers one question after each placement: is a cup standing in this slot?

The overhead cup finder always answers. With TYPESAFE_API_KEY set, Jev answers too. They must
agree; if they don't and OPENAI_API_KEY is set, OpenAI breaks the tie, otherwise it counts as
not placed and the harness looks again.
"""
import asyncio
import base64
import json
import os
import time
import urllib.request

import cv2

from . import eyes

JEV_URL = "https://api.typesafe.ai/v1/systemone"
QUESTION = ("The picture looks straight down at a table. Is an upside-down red cup with a blue sticker "
            "on its base standing in the centre of the picture?")
CRITERIA = {"true": "A round red cup base with its blue sticker, at least partly visible, is at the centre.",
            "false": "The centre is empty, or the cup there is lying on its side."}


def _post(url, body, headers, timeout):
    request = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json", **headers})
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        return json.load(reply)


def _jpeg64(img):
    return base64.b64encode(cv2.imencode(".jpg", img)[1].tobytes()).decode()


def ask_jev(img, timeout=3.0):
    """Probability from 0 to 1 that the answer is yes."""
    reply = _post(os.environ.get("JEV_URL", JEV_URL), {
        "model": os.environ.get("JEV_MODEL", "jev-latest"), "state": "view",
        "assets": {"view": {"type": "image", "format": "jpg", "data_base64": _jpeg64(img)}},
        "questions": {"placed": {"type": "noul", "instructions": QUESTION, "criteria": CRITERIA}},
    }, {"Authorization": f"Bearer {os.environ['TYPESAFE_API_KEY']}", "TypeSafe-Danger-Zone-Images": "true"}, timeout)
    return float(reply["answers"]["placed"]["noul"])


def ask_openai(img):
    from openai import OpenAI
    reply = OpenAI(timeout=15).responses.create(
        model=os.environ.get("OPENAI_MODEL", "gpt-6.3-astra"),
        input=[{"role": "user", "content": [
            {"type": "input_text", "text": QUESTION + " Answer only yes or no."},
            {"type": "input_image", "image_url": "data:image/jpeg;base64," + _jpeg64(img)}]}])
    return reply.output_text.strip().lower().startswith("yes")


async def placed(img, slot, filled, log=print):
    """True when the checkers agree that the slot holds a cup."""
    local = slot in filled
    if not os.environ.get("TYPESAFE_API_KEY"):
        return local
    crop, start = eyes.slot_crop(img, slot), time.monotonic()
    try:
        p = await asyncio.to_thread(ask_jev, crop)
        log(f"Jev: {slot} {p:.2f} in {1000 * (time.monotonic() - start):.0f} ms")
    except Exception as error:      # no network, bad key, rate limit: keep building on the local check
        log(f"Jev unavailable ({type(error).__name__}), using camera check")
        return local
    if (p > .7 and local) or (p < .3 and not local):
        return local
    if os.environ.get("OPENAI_API_KEY"):
        try:
            answer = await asyncio.to_thread(ask_openai, crop)
            log(f"OpenAI settles it: {slot} {'yes' if answer else 'no'}")
            return answer
        except Exception as error:
            log(f"OpenAI unavailable ({type(error).__name__})")
    log(f"checkers disagree on {slot}")
    return False
