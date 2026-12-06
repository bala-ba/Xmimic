#!/usr/bin/env bash
# MuJoCo 4.0 for the simulator. Jazzy uses the official Python 3.12 wheel.
# PyPI MuJoCo 4.0 needs Python >= 3.11, but ROS 2 Humble rclpy is Python 3.10.
# The official 4.0 C library is built with clang/libc++, so the core bindings cannot be
# compiled against it with GCC (std::string layout mismatch -> segfault on MjSpec names).
# On Humble build both the C library and the bindings with the system GCC.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PY=${PYTHON:-/usr/bin/python3}
export PATH="$ROOT/vendor/bin:$PATH"
UV=${UV:-uv}
JOBS=${JOBS:-8}
WHEEL_DIR="$ROOT/vendor/wheels"
TAG=$("$PY" -c 'import sys;print(f"cp{sys.version_info[0]}{sys.version_info[1]}")')
case "$TAG" in
  cp312)
    WHEEL="mujoco==4.0.1"
    ROS_LIB=24
    if [[ -d "$ROOT/vendor/sysroot/usr/include/python3.12" ]]; then
      export CPATH="$ROOT/vendor/sysroot/usr/include/python3.12:$ROOT/vendor/sysroot/usr/include${CPATH:+:$CPATH}"
    fi
    ;;
  cp310) WHEEL=$(ls "$WHEEL_DIR"/mujoco_core-4.0.0-"$TAG"-*.whl 2>/dev/null | head -1 || true); ROS_LIB=22 ;;
  *) echo "Use the ROS Python interpreter (3.10 for Humble or 3.12 for Jazzy)." >&2; exit 1 ;;
esac
if [[ -z "$WHEEL" ]]; then
  mkdir -p "$WHEEL_DIR"
  BUILD=$(mktemp -d)
  trap 'rm -rf "$BUILD"' EXIT
  cd "$BUILD"
  git clone -q --depth 1 --branch 4.0.0 https://github.com/google-deepmind/mujoco.git src
  cmake -S src -B src/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$BUILD/lib" \
    -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_BUILD_SIMULATE=OFF \
    -DMUJOCO_TEST_PYTHON_UTIL=OFF -DMUJOCO_WITH_USD=OFF
  nice -n 15 cmake --build src/build -j"$JOBS"
  cmake --install src/build
  mkdir -p "$BUILD/lib/bin/mujoco_plugin"
  cp src/build/lib/mujoco_plugin/*.so "$BUILD/lib/bin/mujoco_plugin/" 2>/dev/null || true
  curl -sSLO https://files.pythonhosted.org/packages/source/m/mujoco-core/mujoco_core-4.0.0.tar.gz
  tar xzf mujoco_core-4.0.0.tar.gz
  sed -i 's/requires-python = ">=3.11"/requires-python = ">=3.10"/' mujoco_core-4.0.0/pyproject.toml
  MUJOCO_PATH="$BUILD/lib" MUJOCO_PLUGIN_PATH="$BUILD/lib/bin/mujoco_plugin" CMAKE_BUILD_PARALLEL_LEVEL="$JOBS" \
    nice -n 15 "$UV" build --wheel --python "$PY" -o "$WHEEL_DIR" mujoco_core-4.0.0
  WHEEL=$(ls "$WHEEL_DIR"/mujoco_core-4.0.0-"$TAG"-*.whl | head -1)
fi
"$UV" venv -q --allow-existing --python "$PY" "$ROOT/.venv-mj4"
grep -v '^mujoco' "$ROOT/requirements.txt" > "$ROOT/.venv-mj4/requirements.txt"
"$UV" pip install -q --python "$ROOT/.venv-mj4/bin/python" -r "$ROOT/.venv-mj4/requirements.txt" \
  "$WHEEL" glfw pyopengl "$ROOT"/sdk/lib/"$ROS_LIB"/sptlib_python-*.whl
"$ROOT/.venv-mj4/bin/python" -c 'import mujoco;s=mujoco.MjSpec();print("MuJoCo",mujoco.__version__,"ready in .venv-mj4")'
