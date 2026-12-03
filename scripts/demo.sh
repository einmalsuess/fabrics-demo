#!/usr/bin/env bash
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
ros_prefix="${ROS_PREFIX:-/opt/ros/lyrical}"
install_root="$root/ros2_ws/install"
casadi_prefix="${CASADI_PREFIX:-$root/.local/casadi}"
case "${1:-}" in
  "")
    bash "$root/scripts/setup.sh" deps
    bash "$root/scripts/setup.sh" casadi
    bash "$root/scripts/setup.sh" build
    ;;
  --run-only)
    if (( $# != 1 )); then
      echo "Usage: bash scripts/demo.sh [--run-only]" >&2
      exit 64
    fi
    ;;
  -h|--help)
    echo "Usage: bash scripts/demo.sh [--run-only]"
    echo "Default: install missing dependencies, build and run the demo."
    exit 0
    ;;
  *)
    echo "Usage: bash scripts/demo.sh [--run-only]" >&2
    exit 64
    ;;
esac

if [[ ! -f "$install_root/setup.bash" ]]; then
  echo "No existing build. Run bash scripts/demo.sh without --run-only." >&2
  exit 1
fi
source "$ros_prefix/setup.bash"
source "$install_root/setup.bash"
export LD_LIBRARY_PATH="$casadi_prefix/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export PHASE3_ROOT="$root" PHASE3_INSTALL_ROOT="$install_root"
export PHASE3_SENSOR_CONFIG="$install_root/simulation/share/simulation/config/sensors.yaml"
export PHASE3_PLANNER_CONFIG="$root/configs/demo.yaml"
export PHASE3_SECONDARY_CAMERA=true
export AB_RUNTIME="$root/scripts/runtime.sh" SIM_SPEED_FACTOR=1.0

mkdir -p "$root/runs"
run="$(mktemp -d "$root/runs/demo-XXXXXX")"
export PHASE3_DESCRIPTION="$run/panda.urdf"
export FABRICS_DEMO_RUN="$run"
xacro "$root/ros2_ws/src/description/urdf/panda.urdf.xacro" \
  "headless:=${HEADLESS:-false}" "mujoco_model:=$root/models/scene.xml" -o "$PHASE3_DESCRIPTION"

if [[ "${HEADLESS:-false}" == false ]]; then
  vendor="$ros_prefix/opt/mujoco_vendor"
  cc -shared -fPIC -O2 -Wall -Wextra -I"$vendor/include" "$root/scripts/viewer.c" \
    -o "$run/viewer.so" -L"$vendor/lib" -Wl,-rpath,"$vendor/lib" -lmujoco -lglfw -ldl
  export FABRICS_CAMERA_EGL="${FABRICS_CAMERA_EGL:-1}"
fi

if [[ "${USE_EXISTING_ZENOH_ROUTER:-0}" != 1 ]]; then
  "$ros_prefix/lib/rmw_zenoh_cpp/rmw_zenohd" >"$run/zenoh.log" 2>&1 &
  router=$!
  trap 'kill -TERM "$router" 2>/dev/null || true; wait "$router" 2>/dev/null || true' EXIT
  sleep .5
  kill -0 "$router"
fi

if [[ "${HEADLESS:-false}" == false ]]; then
  export FABRICS_VIEWER_PRELOAD="$run/viewer.so"
fi
python3 "$root/scripts/verify_demo.py"
