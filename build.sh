#!/bin/bash
# Build script for piper_ros

set -e

echo "Building piper_ros packages..."
# #source /opt/ros/humble/setup.bash
colcon build
echo "piper_ros build completed successfully!"
