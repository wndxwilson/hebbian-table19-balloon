"""Read-only wrist and joint samples for the laptop's /live page."""
import json
import threading
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from unittest.mock import Mock

from website import server


def test_live_sample_expires_each_stream_without_replaying_images(monkeypatch):
    name = server.SETTINGS["live_cameras"]["arm1"]
    monkeypatch.setattr(server, "start_cloud_reader", Mock())
    monkeypatch.setattr(server, "camera_until", 0)
    monkeypatch.setattr(server.time, "time", lambda: 20)
    monkeypatch.setattr(server, "latest", {"sampled": 19000})
    monkeypatch.setattr(server, "available", [name])
    monkeypatch.setattr(server, "cameras", {"arm1": dict(name=name, at=19.5, image="jpeg")})
    sample = server.live_sample(None)
    assert sample["arm"]["sampled"] == 19000
    assert sample["wrist"]["image"] == "jpeg"
    assert server.live_sample("19500")["wrist"] == dict(name=name, at=19.5)
    server.latest["sampled"] = 16000
    assert server.live_sample(None)["arm"] is None
    assert server.live_sample(None)["wrist"]
    server.latest["sampled"] = 20000
    server.cameras["arm1"]["at"] = 17
    assert server.live_sample(None)["arm"]
    assert server.live_sample(None)["wrist"] is None


def test_live_page_only_queries_read_only_feedback_from_same_origin(monkeypatch):
    reader = Mock()
    monkeypatch.setattr(server, "start_cloud_reader", reader)
    monkeypatch.setattr(server, "camera_until", 0)
    monkeypatch.setattr(server, "ROBOT", "test-robot")
    monkeypatch.setattr(server, "cloud_status", "Sign in to RUA Cloud")
    with ThreadingHTTPServer(("127.0.0.1", 0), server.Viewer) as httpd:
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()

        def get(path, **headers):
            conn = HTTPConnection(*httpd.server_address, timeout=3)
            try:
                conn.request("GET", path, headers={"Host": "127.0.0.1:8191", **headers})
                res = conn.getresponse()
                return res.status, res.read()
            finally:
                conn.close()

        try:
            assert b"Wrist camera" in get("/live")[1]
            for path in ("/live.js", "/live.css", "/wall-view.js", "/canvas-view.js", "/api/scene"):
                assert get(path)[0] == 200
            headers = {"X-Table19": "live"}
            assert get("/live/sample")[0] == 403
            assert get("/live/sample", **headers, **{"Sec-Fetch-Site": "cross-site"})[0] == 403
            reader.assert_not_called()
            status, body = get("/live/sample", **headers)
            assert status == 200
            assert json.loads(body)["robot"] == "test-robot"
            assert json.loads(body)["status"] == "auth"
            reader.assert_called_once_with()
        finally:
            httpd.shutdown()
            thread.join()
