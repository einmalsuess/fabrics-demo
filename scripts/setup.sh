#!/usr/bin/env bash
set -eo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
source /etc/os-release
if [[ "${ID}" != ubuntu || "${VERSION_ID}" != 26.04 ]]; then
  echo "Ubuntu 26.04 is required; detected ${PRETTY_NAME}" >&2
  exit 64
fi
runtime_dir="${project_root}/.local"
casadi_prefix="${CASADI_PREFIX:-${runtime_dir}/casadi}"
mkdir -p "${runtime_dir}"

install_dependencies() {
  local package
  local missing=()
  local packages=(
    ros-lyrical-ros-base
    build-essential cmake curl git libboost-dev libeigen3-dev libyaml-cpp-dev
    libssl-dev libopencv-dev libglfw3-dev libosmesa6-dev libegl1-mesa-dev
    python3-colcon-common-extensions ros-lyrical-ament-cmake-gtest
    ros-lyrical-cv-bridge ros-lyrical-image-transport
    ros-lyrical-mujoco-ros2-control ros-lyrical-force-torque-sensor-broadcaster
    ros-lyrical-joint-state-broadcaster ros-lyrical-joint-trajectory-controller
    ros-lyrical-parallel-gripper-controller ros-lyrical-robot-state-publisher
    ros-lyrical-xacro ros-lyrical-tf2-ros ros-lyrical-rmw-zenoh-cpp
  )
  for package in "${packages[@]}"; do
    if [[ "$(dpkg-query -W -f='${db:Status-Abbrev}' "$package" 2>/dev/null)" != "ii " ]]; then
      missing+=("$package")
    fi
  done
  if (( ${#missing[@]} == 0 )); then
    return
  fi

  sudo apt-get update
  sudo apt-get install -y ca-certificates curl software-properties-common
  sudo add-apt-repository -y -n universe
  if [[ "$(dpkg-query -W -f='${db:Status-Abbrev}' ros2-apt-source 2>/dev/null)" != "ii " ]]; then
    local source_deb="${runtime_dir}/ros2-apt-source_1.3.0.resolute_all.deb"
    curl -fL --retry 3 \
      https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.resolute_all.deb \
      -o "$source_deb"
    printf '%s  %s\n' e70bc980395f4a3b366b9c5e7f8f9b4d63a4064fb115f6ff3bc52f7faa02ef69 "$source_deb" |
      sha256sum -c -
    sudo apt-get install -y "$source_deb"
  fi
  sudo apt-get update
  sudo apt-get install -y "${missing[@]}"
}

case "${1:-}" in
  deps)
    install_dependencies
    ;;
  casadi)
    if [[ -f "$casadi_prefix/lib/cmake/casadi/casadi-config.cmake" &&
          -e "$casadi_prefix/lib/libcasadi.so" ]]; then
      exit 0
    fi
    archive="${runtime_dir}/casadi-3.8.0.tar.gz"
    curl -fL --retry 3 https://github.com/casadi/casadi/archive/refs/tags/3.8.0.tar.gz -o "${archive}"
    echo "c1daf1d4400f094ee775a792b1820deb8c8ca92b2db7d66c0d1005f86cce92dd  ${archive}" | sha256sum -c -
    mkdir -p "${runtime_dir}/casadi-source"
    tar -xzf "${archive}" --strip-components=1 -C "${runtime_dir}/casadi-source"
    cmake -S "${runtime_dir}/casadi-source" -B "${runtime_dir}/casadi-build" \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${casadi_prefix}" \
      -DWITH_PYTHON=OFF -DWITH_MATLAB=OFF -DWITH_OCTAVE=OFF -DWITH_JSON=OFF \
      -DWITH_SUNDIALS=OFF -DWITH_CSPARSE=OFF -DWITH_TINYXML=OFF \
      -DWITH_FMI2=OFF -DWITH_FMI3=ON -DWITH_QPOASES=OFF \
      -DWITH_EXAMPLES=OFF -DWITH_DOC=OFF -DBUILD_TESTING=OFF
    cmake --build "${runtime_dir}/casadi-build" --parallel "${BUILD_JOBS:-2}"
    cmake --install "${runtime_dir}/casadi-build"
    ;;
  build)
    if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
      echo "ROS 2 Lyrical is missing. Run bash scripts/setup.sh deps." >&2
      exit 69
    fi
    source /opt/ros/lyrical/setup.bash
    export CMAKE_PREFIX_PATH="${casadi_prefix}:${CMAKE_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="${casadi_prefix}/lib:${LD_LIBRARY_PATH:-}"
    export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-1}"
    export MAKEFLAGS="-j${BUILD_JOBS:-1}"
    cd "${project_root}/ros2_ws"
    colcon --log-base log build --build-base build \
      --install-base install --executor sequential --symlink-install \
      --packages-select motion core \
      interfaces description simulation \
      perception bringup \
      --cmake-args "-Dcasadi_DIR=${casadi_prefix}/lib/cmake/casadi" -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Release}" -DBUILD_TESTING=ON
    ;;
  *) echo "usage: bash scripts/setup.sh {deps|casadi|build}" >&2; exit 64 ;;
esac
