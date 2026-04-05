#!/bin/bash
source ~/.bashrc
# export DISPLAY=:0
source /opt/ros/humble/setup.bash
source ~/THEMIS/THEMIS/ros2_ws/install/setup.bash
ros2 launch navigation auto_navigation.launch.py use_sim_time:=false use_rviz:=false
