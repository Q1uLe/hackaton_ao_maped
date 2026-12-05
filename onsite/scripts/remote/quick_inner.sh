#!/usr/bin/env bash
# Runs INSIDE the base image started by scripts/quick.sh (mounted at /opt/go1/scripts).
#   quick_inner.sh gait [go1_gait.run args...]       RL gait runtime
#   quick_inner.sh gait-teleop [go1_gait.teleop args]
#   quick_inner.sh driver [launch args...]           stock-gait driver (go1_highlevel)
#   quick_inner.sh driver-teleop
#   quick_inner.sh shell
# Prepares the Python path (SDK wheel and crcmod come from the cache directory /cache, downloaded once,
# SHA256 pinned), then starts the component. Needs from the base image: python3.10, numpy, curl, tar;
# colcon + ROS 2 Humble for the driver. No pip and no root are required.
set -eo pipefail
mode="${1:-shell}"; shift || true

CACHE=/cache
PYDEPS=$CACHE/pydeps
mkdir -p "$PYDEPS" "$CACHE/ws"
export PYTHONPATH="$PYDEPS:/opt/go1/gait:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
export HOME="${HOME:-/tmp}"; [ -w "$HOME" ] || export HOME=/tmp

die() { echo "[quick] ERROR: $*" >&2; exit 1; }
info() { echo "[quick] $*"; }

case "$(uname -m)" in
    aarch64) WHEEL_ARCH=aarch64; WHEEL_SHA=6fcd000f40db7ec5b5af65a371a9e519d3f52285177324dcb9069ed3a8228ba6;;
    x86_64)  WHEEL_ARCH=x86_64;  WHEEL_SHA=a10f786294f7f4b89c4fbf5e59962b9cd38194df761f2b4bfd6b09162f22e16e;;
    *) die "unsupported architecture $(uname -m)";;
esac
WHEEL="free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_${WHEEL_ARCH}.whl"
WHEEL_URL="https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/$WHEEL"
CRC_FILE=crcmod-1.7.tar.gz
CRC_SHA=dc7051a0db5f2bd48665a990d3ec1cc305a466a77358ca4492826f41f283601e
CRC_URL="https://files.pythonhosted.org/packages/6b/b0/e595ce2a2527e169c3bcd6c33d2473c1918e0b7f6826a043ca1245dd4e5b/$CRC_FILE"

fetch() {  # fetch <file> <url> <sha256>: use the cached copy if its hash matches, else download
    local file="$CACHE/$1" url="$2" sha="$3"
    if [ -f "$file" ] && echo "$sha  $file" | sha256sum -c - >/dev/null 2>&1; then return 0; fi
    rm -f "$file"
    info "downloading $1"
    curl -fsSL --connect-timeout 10 --max-time 120 -o "$file" "$url" || \
        die "cannot download $url (no network from the robot?). Copy the file $1 into the cache directory on the host (GO1_CACHE_DIR, default ~/go1-cache) from any machine with internet and retry."
    echo "$sha  $file" | sha256sum -c - >/dev/null || { rm -f "$file"; die "SHA256 of $1 does not match the pinned value"; }
}

python3 - <<'PY' || die "python3 is not 3.10 or numpy is missing in this base image (gait needs numpy)"
import sys
import numpy
assert sys.version_info[:2] == (3, 10), sys.version
PY

if ! python3 -c "import robot_interface, ucl.go1" 2>/dev/null; then
    fetch "$WHEEL" "$WHEEL_URL" "$WHEEL_SHA"
    info "unpacking the SDK wheel into the cache (no pip needed)"
    python3 -m zipfile -e "$CACHE/$WHEEL" "$PYDEPS"
fi
if ! python3 -c "import crcmod" 2>/dev/null; then
    fetch "$CRC_FILE" "$CRC_URL" "$CRC_SHA"
    info "building crcmod 1.7 (C extension, needs gcc and Python.h)"
    rm -rf "$CACHE/crc_build" && mkdir -p "$CACHE/crc_build" && tar -xzf "$CACHE/$CRC_FILE" -C "$CACHE/crc_build"
    ( cd "$CACHE/crc_build/crcmod-1.7" && python3 setup.py -q build --build-lib "$PYDEPS" >/dev/null 2>&1 ) || true
    if ! python3 -c "import crcmod" 2>/dev/null; then
        cp -r "$CACHE/crc_build/crcmod-1.7/python3/crcmod" "$PYDEPS/"
    fi
    rm -rf "$CACHE/crc_build"
fi
python3 -c "import robot_interface; from ucl.go1 import Go1Client; print('[quick] SDK import OK')" || die "SDK import failed"
if python3 -c "from crcmod import _crcfunext" 2>/dev/null; then
    info "crcmod: C extension"
else
    echo "[quick] WARNING: crcmod runs in PURE PYTHON (slow CRC: the 500 Hz loop will not keep up). Install python3-crcmod" >&2
    echo "[quick]          (apt, as root) or use the full image." >&2
fi

ros_env() {
    set +eu
    # shellcheck disable=SC1091
    source /opt/go1/env.sh   # ROS, RMW, DDS config, overlay $GO1_OVERLAY=/cache/ws
    set -e
}
need_domain() { [ -n "${ROS_DOMAIN_ID:-}" ] || die "ROS_DOMAIN_ID is not set (assigned by the organisers)"; }

build_driver() {
    command -v colcon >/dev/null || die "colcon is missing in this base image"
    info "colcon build go1_highlevel (incremental, cache: $CACHE/ws)"
    ( cd "$CACHE/ws" && colcon build --base-paths /ws/src --packages-select go1_highlevel 2>&1 | tail -3 )
    [ -f "$CACHE/ws/install/setup.bash" ] || die "go1_highlevel did not build"
}

case "$mode" in
    gait)
        cd /opt/go1/gait
        info "go1_gait.run $*  (without --enable-motion nothing is sent: it only waits for telemetry)"
        exec python3 -m go1_gait.run --config config/robot.json "$@";;
    gait-teleop)
        cd /opt/go1/gait
        [ -t 0 ] || die "the teleop needs a terminal (run quick.sh from an interactive shell)"
        exec python3 -m go1_gait.teleop "$@";;
    driver)
        need_domain; build_driver; ros_env
        exec ros2 launch go1_highlevel highlevel.launch.py "$@";;
    driver-teleop)
        need_domain; ros_env
        [ -t 0 ] || die "the teleop needs a terminal (run quick.sh from an interactive shell)"
        exec ros2 run go1_highlevel teleop_keyboard "$@";;
    shell)
        ros_env 2>/dev/null || true
        exec bash;;
    *) die "unknown mode $mode";;
esac
