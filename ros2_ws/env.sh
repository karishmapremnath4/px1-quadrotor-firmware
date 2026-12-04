# Source this before working with the px1_ros workspace.
#   source env.sh
#
# Works under bash and zsh. macOS defaults to zsh, and the ROS overlay has a
# separate script for each.
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate ros2
if [ -n "${ZSH_VERSION:-}" ]; then
  export PX1_ROOT="$(cd "$(dirname "${(%):-%x}")/.." && pwd)"
else
  export PX1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PX1_ROOT/ros2_ws/cyclonedds.xml"
# Pick the overlay for the shell actually running. BASH_SOURCE is unset under
# zsh, so the directory comes from ${(%):-%x} there. Sourcing setup.bash from
# zsh half works and then fails looking for local_setup.sh, which is a
# confusing way to find out your shell is not the one the script assumed.
if [ -n "${ZSH_VERSION:-}" ]; then
  _px1_here="$(cd "$(dirname "${(%):-%x}")" && pwd)"
  source "$_px1_here/install/setup.zsh"
else
  _px1_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  source "$_px1_here/install/setup.bash"
fi
unset _px1_here
echo "px1_ros ready: ROS $ROS_DISTRO, RMW $RMW_IMPLEMENTATION, root $PX1_ROOT"
