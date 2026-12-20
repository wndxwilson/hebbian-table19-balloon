"""Run the wall transfer by default, or the 18-block picker for an explicit block or arm count."""
import os
import runpy
import sys

if __name__ == "__main__":
    picker = any(arg.split("=", 1)[0] in ("--block", "--arms") for arg in sys.argv[1:])
    if sys.platform == "darwin" or os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
        sys.argv.insert(1, "--viewer")
    if not picker:
        sys.argv[1:1] = ["--picture", "out/blocks.png"]
    runpy.run_module("demos.blocks.pick" if picker else "demos.wall.harness", run_name="__main__")
