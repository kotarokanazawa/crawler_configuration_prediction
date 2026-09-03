#!/usr/bin/env bash
set -euo pipefail

ros_distro="${ROS_DISTRO:-humble}"
ros_setup="/opt/ros/${ros_distro}/setup.bash"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${script_dir}" == */install/*/lib/crawler_configuration_prediction ]]; then
  workspace_dir="$(cd -- "${script_dir}/../../../.." && pwd)"
else
  workspace_dir="$(cd -- "${script_dir}/../../.." && pwd)"
fi
package_dir="${workspace_dir}/src/crawler_configuration_prediction"

if [[ ! -f "${ros_setup}" ]]; then
  echo "ROS 2 ${ros_distro} was not found at ${ros_setup}." >&2
  echo "Install ROS 2 first or set ROS_DISTRO to an installed distribution." >&2
  exit 1
fi

if ! command -v rosdep >/dev/null 2>&1 || ! command -v colcon >/dev/null 2>&1; then
  sudo apt-get update
  sudo apt-get install -y python3-colcon-common-extensions python3-rosdep
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

# shellcheck disable=SC1090
source "${ros_setup}"
rosdep install \
  --from-paths "${package_dir}" \
  --ignore-src \
  --rosdistro "${ros_distro}" \
  -r -y

cd "${workspace_dir}"
colcon build \
  --packages-select crawler_configuration_prediction \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo
echo "Build complete. Before running, execute:"
echo "  source ${workspace_dir}/install/setup.bash"
