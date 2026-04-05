#!/bin/bash
source ~/.bashrc
# export DISPLAY=:0
source /opt/ros/humble/setup.bash

echo "Starting click_to_map_converter.py ..."
ros2 run object_detection  click_to_map_converter1126



