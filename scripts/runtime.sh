#!/usr/bin/env bash
set -eo pipefail

project_root="${PHASE3_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)}"
ros_distro="${ROS_DISTRO:-jazzy}"
install_root="${PHASE3_INSTALL_ROOT:-${project_root}/ros2_ws/install}"
description="${PHASE3_DESCRIPTION:?Generate the URDF with scripts/demo.sh}"
controllers="${install_root}/description/share/description/config/controllers.yaml"
sensors="${PHASE3_SENSOR_CONFIG:-${install_root}/simulation/share/simulation/config/sensors.yaml}"
planner_config="${PHASE3_PLANNER_CONFIG:-${project_root}/configs/demo.yaml}"
perception="${install_root}/bringup/share/bringup/config/perception.yaml"
sim_node="/opt/ros/${ros_distro}/lib/mujoco_ros2_control/ros2_control_node"
state_publisher="/opt/ros/${ros_distro}/lib/robot_state_publisher/robot_state_publisher"
sensor_node="${install_root}/simulation/lib/simulation/sensor_effects_node"
detector_node="${install_root}/perception/lib/perception/detector_node"
planner_node="${install_root}/bringup/lib/bringup/planner_node"
evaluator_node="${install_root}/bringup/lib/bringup/evaluator_node"
camera_node="${install_root}/bringup/lib/bringup/camera_trigger_node"
bootstrap_node="${install_root}/bringup/lib/bringup/controller_bootstrap_node"

source "/opt/ros/${ros_distro}/setup.bash"
source "${install_root}/setup.bash"
set -u

for executable in "${sim_node}" "${state_publisher}" "${sensor_node}" "${detector_node}" \
                  "${planner_node}" "${evaluator_node}" "${bootstrap_node}" "${camera_node}"; do
  if [[ ! -x "${executable}" ]] || [[ "$(od -An -tx1 -N4 "${executable}" | tr -d ' \n')" != "7f454c46" ]]; then
    echo "runtime executable is missing or not ELF: ${executable}" >&2
    exit 66
  fi
done
for input in "${description}" "${controllers}" "${sensors}" "${perception}" "${planner_config}"; do
  [[ -r "${input}" ]] || { echo "runtime input is missing: ${input}" >&2; exit 66; }
done

robot_description="$(<"${description}")"
# Lyrical requires a parameter file on each controller.
controller_parameter_args=()
for controller in joint_state_broadcaster force_torque_sensor_broadcaster arm_controller gripper_controller; do
  controller_parameter_args+=(-p "${controller}.params_file:=['${controllers}']")
done
children=()
cleanup() {
  trap - EXIT INT TERM
  if ((${#children[@]})); then
    kill -TERM "${children[@]}" 2>/dev/null || true
    for _ in {1..50}; do
      alive=0
      for child in "${children[@]}"; do
        if kill -0 "${child}" 2>/dev/null; then alive=1; break; fi
      done
      ((alive == 0)) && break
      sleep 0.1
    done
    kill -KILL "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

LD_PRELOAD="${FABRICS_VIEWER_PRELOAD:-}" "${sim_node}" --ros-args --params-file "${controllers}" --params-file "${sensors}" \
  -p use_sim_time:=true -p "robot_description:=${robot_description}" \
  "${controller_parameter_args[@]}" &
children+=("$!")
"${state_publisher}" --ros-args -p use_sim_time:=true \
  -p "robot_description:=${robot_description}" &
children+=("$!")
"${sensor_node}" --ros-args --params-file "${sensors}" -p use_sim_time:=true \
  -p "sensor_seed:=${PHASE3_SENSOR_SEED:-20260907}" \
  -p "secondary_camera_enabled:=${PHASE3_SECONDARY_CAMERA:-false}" &
children+=("$!")

"${camera_node}" &
children+=("$!")

"${bootstrap_node}" --ros-args -p service_timeout_s:="${PHASE3_SERVICE_TIMEOUT_S:-60.0}"

"${detector_node}" --ros-args --params-file "${perception}" \
  -p "secondary_camera_enabled:=${PHASE3_SECONDARY_CAMERA:-false}" &
children+=("$!")
"${planner_node}" --ros-args --params-file "${perception}" \
  -p "config_path:=${planner_config}" &
children+=("$!")
if [[ "${PHASE3_EVALUATE:-true}" == "true" ]]; then
  "${evaluator_node}" --ros-args -p use_sim_time:=true \
    -p "output_directory:=${PHASE3_OUTPUT_DIRECTORY:-${project_root}/artifacts/phase3}" \
    -p "run_id:=${PHASE3_RUN_ID:-latest}" &
  children+=("$!")
fi

set +e
wait -n "${children[@]}"
status=$?
set -e
if ((status == 0)); then status=1; fi
exit "${status}"
