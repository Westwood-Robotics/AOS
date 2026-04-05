#!/bin/bash
sleep 20s
source ~/.bashrc
# export DISPLAY=:0
source /opt/ros/humble/setup.bash
source ~/THEMIS/THEMIS/ros2_ws/install/setup.bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxm camera_name:=zedxm namespace:=zedxm

