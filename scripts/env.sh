# Run with "source scripts/env.sh" from a clean Bash terminal.
_ranger_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$_ranger_root/install/local_setup.bash" ]]; then
  echo "Build the workspace at $_ranger_root first." >&2
  return 1
fi
source /opt/ros/humble/setup.bash || return 1
if [[ -f "$_ranger_root/deps/nav2/local_setup.bash" ]]; then
  source "$_ranger_root/deps/nav2/local_setup.bash" || return 1
fi
source "$_ranger_root/install/local_setup.bash" || return 1
export IGN_PARTITION=soy_sim_100
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=100 OPENBLAS_NUM_THREADS=1
if [[ "$(ros2 pkg prefix ranger_gazebo)" != "$_ranger_root/install/ranger_gazebo" ]]; then
  echo "Expected isolated colcon install in $_ranger_root" >&2
  return 1
fi
unset _ranger_root
