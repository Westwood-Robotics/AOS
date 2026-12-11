#!/bin/bash

cd /home/nvidia/THEMIS/THEMIS/Python

pkill screen

screen -dmS jetson

screen -S jetson -X screen -t point

screen -S jetson -X screen -t navigation

screen -S jetson -X screen -t localization

screen -S jetson -X screen -t interaction

screen -S jetson -X screen -t zed

sleep 10s

echo nvidia | sudo -S jetson_clocks --fan

screen -S jetson -p zed -X stuff 'source /home/nvidia/.bashrc && ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxm camera_name:=zedxm namespace:=zedxm^M'

screen -S jetson -p point -X stuff 'source /home/nvidia/.bashrc && ros2 launch robot_self_filter self_filter.launch.py robot_description:="$(xacro /home/nvidia/THEMIS/THEMIS/ros2_ws/src/TH02-A7.urdf)" filter_config:=/home/nvidia/THEMIS/THEMIS/ros2_ws/src/example.yaml^M'

#screen -S jetson -p point -X stuff 'python3 -m point_cloud_cut^M'

screen -S jetson -p navigation -X stuff 'source /home/nvidia/.bashrc && ros2 launch navigation auto_navigation.launch.py use_sim_time:=false use_rviz:=false^M'

screen -S jetson -p localization -X stuff 'source /home/nvidia/.bashrc && ros2 launch rtabmap_examples zed.launch.py localization:=true^M'

screen -S jetson -p interaction -X stuff 'python3 /home/nvidia/THEMIS/THEMIS/Python/realObstacle_Avoidancepoint0409inzedxm.py^M'

