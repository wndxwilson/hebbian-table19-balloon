#!/usr/bin/env bash
# Builds RUA's server and camera program from a pinned commit. Run with: pixi run build-rua
set -euo pipefail
cd "$(dirname "$0")/.."
COMMIT=45d359c4540dd4cf2234f6a84bcf604a56111c4e
mkdir -p third_party
[ -d third_party/rua ] || git clone https://github.com/Hebbian-Robotics/rua third_party/rua
cd third_party/rua
[ "$(git rev-parse HEAD)" = "$COMMIT" ] || { git fetch --depth 1 origin $COMMIT && git checkout -q $COMMIT; }
export CARGO_HOME="$PWD/../.cargo" PROTOC="$CONDA_PREFIX/bin/protoc" LIBCLANG_PATH="$CONDA_PREFIX/lib"
if [ "$(uname)" = Darwin ]; then
    # RUA is built with Apple's own compiler
    xcrun --find clang >/dev/null 2>&1 || { echo "Run this first: xcode-select --install"; exit 1; }
    export CC="$(xcrun --find clang)" CXX="$(xcrun --find clang++)" SDKROOT="$(xcrun --show-sdk-path)"
else
    export CC=clang CXX=clang++
    export PKG_CONFIG_PATH="$CONDA_PREFIX/lib/pkgconfig:$CONDA_PREFIX/share/pkgconfig"
fi
PYTHON="$CONDA_PREFIX/../default/bin/python"
PYTHONPATH=tooling "$PYTHON" -c "from pathlib import Path; from rua_dev.robot_assets import prepare_robot_assets as p; p(Path.cwd())"
(cd examples/mujoco_sim && "$PYTHON" -c "from so101_model import *; prepare_so101_mujoco_model(So101MujocoModelPin.load())")
cargo build --locked --release -p hebbian-rua-server
cargo build --locked --release -p livekit-cameras
ls -la target/release/hebbian-rua-server target/release/hebbian-rua-media
