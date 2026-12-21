#!/usr/bin/env bash
# Build the two ROS packages with Ubuntu's Python, outside the inference venv.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
export PATH="/usr/bin:$PATH"
export PYTHONNOUSERSITE=1
# Recursive discovery stops at the package.xml in this directory.
colcon build --paths . vendor/g1_interfaces --packages-up-to handshake_node
