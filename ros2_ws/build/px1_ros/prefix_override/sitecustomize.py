import sys
if sys.prefix == '/Users/karishmapremnath/miniforge3/envs/ros2':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/Users/karishmapremnath/demo/drone-fw/ros2_ws/install/px1_ros'
