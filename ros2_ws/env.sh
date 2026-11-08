# Source this before working with the px1_ros workspace.
#   source env.sh
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate ros2
export PX1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/cyclonedds.xml"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/install/setup.bash"
echo "px1_ros ready: ROS $ROS_DISTRO, RMW $RMW_IMPLEMENTATION, root $PX1_ROOT"
