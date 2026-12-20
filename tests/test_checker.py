"""The Jev check against a stand-in server that answers in Jev's documented format. No network or key needed."""
import asyncio
import base64
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import numpy as np
import pytest

from demos.cups import checker

IMG = np.zeros((720, 960, 3), np.uint8)


@pytest.fixture
def jev(monkeypatch):
    seen = {"probability": .95, "status": 200}

    class Reply(BaseHTTPRequestHandler):
        def do_POST(self):
            seen["headers"] = dict(self.headers)
            seen["body"] = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            body = json.dumps({"answers": {"placed": {"noul": seen["probability"]}}}).encode()
            self.send_response(seen["status"])
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass
    server = HTTPServer(("127.0.0.1", 0), Reply)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    monkeypatch.setenv("JEV_URL", f"http://127.0.0.1:{server.server_port}")
    monkeypatch.setenv("TYPESAFE_API_KEY", "test")
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    yield seen
    server.shutdown()


def ask(filled, log=lambda _: None):
    return asyncio.run(checker.placed(IMG, "1C", filled, log))


def test_request_format(jev):
    assert ask({"1C"})
    assert jev["headers"]["Authorization"] == "Bearer test"
    image = jev["body"]["assets"]["view"]
    assert base64.b64decode(image["data_base64"])[:2] == b"\xff\xd8"
    assert jev["body"]["questions"]["placed"]["type"] == "noul"


@pytest.mark.parametrize("probability, camera, expected", [
    (.95, True, True), (.05, False, False),         # agree
    (.05, True, False), (.95, False, False), (.5, True, False)])    # disagree or unsure: not placed
def test_must_agree(jev, probability, camera, expected):
    jev["probability"] = probability
    assert ask({"1C"} if camera else set()) is expected


def test_openai_breaks_ties(jev, monkeypatch):
    jev["probability"] = .05
    monkeypatch.setenv("OPENAI_API_KEY", "test")
    monkeypatch.setattr(checker, "ask_openai", lambda img: True)
    assert ask({"1C"})


def test_outage_falls_back_to_camera(jev):
    jev["status"] = 500
    lines = []
    assert ask({"1C"}, lines.append) and "unavailable" in lines[0]
