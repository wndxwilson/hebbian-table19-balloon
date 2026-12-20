"""Cache pinned SO-101 geometry and Three.js locally, outside the repository."""
import hashlib
import tomllib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import urlopen

CACHE = Path(__file__).resolve().parents[1] / "third_party/arm-viewer"


def prepare():
    pin = tomllib.loads(Path(__file__).with_name("assets.toml").read_text())
    base = f"https://raw.githubusercontent.com/{pin['repository']}/{pin['revision']}/{pin['asset_directory']}"
    files = [(path, f"{base}/{path}", digest) for path, digest in pin["files"].items()]
    for path in ("build/three.module.js", "build/three.core.js", "examples/jsm/loaders/STLLoader.js",
                 "examples/jsm/controls/OrbitControls.js", "LICENSE"):
        files.append((f"three/{path}", f"https://cdn.jsdelivr.net/npm/three@0.187.0/{path}", None))

    def fetch(item):
        path, url, digest = item
        target = CACHE / path
        if target.exists() and (not digest or hashlib.sha256(target.read_bytes()).hexdigest() == digest):
            return
        with urlopen(url, timeout=30) as response:
            data = response.read()
        if digest and hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(f"Model checksum mismatch for {path}")
        target.parent.mkdir(exist_ok=True, parents=True)
        target.write_bytes(data)

    with ThreadPoolExecutor(6) as pool:
        list(pool.map(fetch, files))
