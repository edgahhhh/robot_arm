#/bin/bash!
# gz bridge

set -e

YAML_PATH=/workspace/Tools/Simulation/config/gz_bridge.yaml

ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=$YAML_PATH
