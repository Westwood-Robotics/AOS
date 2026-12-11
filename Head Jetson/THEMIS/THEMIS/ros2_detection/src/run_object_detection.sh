#!/bin/bash
source ~/.bashrc
source /opt/ros/humble/setup.bash

screen -S detection -X quit
screen -dmS detection
screen -S detection -X screen -t click
screen -S detection -X screen -t track
screen -S detection -X screen -t traj
screen -S detection -X screen -t headmove
screen -S detection -X screen -t detect
screen -S detection -X screen -t point
screen -S detection -X screen -t task
screen -S detection -X screen -t fit
sleep 1
screen -S detection -p detect  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
screen -S detection -p detect  -X stuff 'ros2 run themis_perception_cpp_fit object_obb_detection_cpp^M'

echo '====== THEMIS detect ======'

screen -S detection -p track  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
screen -S detection -p track  -X stuff 'ros2 run themis_perception_cpp_fit object_obb_track_cpp^M'
echo '====== THEMIS track ======'
screen -S detection -p traj  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
screen -S detection -p traj  -X stuff 'ros2 run themis_perception_cpp_fit object_obb_interaction_0806_cpp^M'
echo '====== THEMIS traj ======'


screen -S detection -p headmove  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
#screen -S detection -p headmove  -X stuff 'python3 /home/nvidia/THEMIS/THEMIS/ros2_detection/src/themis_perception_cpp_fit/python/headmovetrack_b_pick_place.py^M'
screen -S detection -p headmove  -X stuff 'ros2 run themis_perception_cpp_fit headmovetrack7_v2_cpp^M'

echo '====== THEMIS headmove ======'

screen -S detection -p point  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
screen -S detection -p point  -X stuff 'ros2 run themis_perception_cpp_fit real_obstacle_avoidance_point_cpp^M'
echo '====== THEMIS point ======'
screen -S detection -p fit  -X stuff 'source /home/nvidia/THEMIS/THEMIS/ros2_detection/install/setup.bash^M'
screen -S detection -p fit  -X stuff ' ros2 run object_fit perception_node_V1 ^M'
screen -S detection -p task  -X stuff ' ros2 run object_fit task_success^M'
