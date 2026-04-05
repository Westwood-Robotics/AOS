#!/bin/bash
source ~/.bashrc
source /opt/ros/humble/setup.bash

screen -S detection -X quit
screen -dmS detection
screen -S detection -X screen -t track
screen -S detection -X screen -t headmove
screen -S detection -X screen -t detect

sleep 1
screen -S detection -p detect  -X stuff 'source /opt/ros/humble/setup.bash^M'
screen -S detection -p detect  -X stuff 'ros2 run object_detection object_obb_detection0113  --yolo_v8_checkpoint /home/nvidia/THEMIS/THEMIS/ros2_detection/weights/obb_new.engine ^M'
#screen -S detection -p detect  -X stuff 'python3  /home/nvidia/ros2_detection/src/object_obb_detection0113.py  --yolo_v8_checkpoint /home/nvidia/ros2_detection/weights/obb_new.engine ^M'
echo '====== THEMIS object_detection ======'
sleep 1

screen -S detection -p track  -X stuff 'ros2 run object_detection object_obb_track0123^M'
#screen -S detection -p track  -X stuff 'python3 /home/nvidia/ros2_detection/src/object_obb_track0123.py^M'
echo '====== THEMIS object_track ======'

screen -S detection -p headmove  -X stuff 'ros2 run object_detection zed2i_moveby_targetobj1124IK^M'
# screen -S detection -p headmove  -X stuff 'python3  /home/nvidia/ros2_detection/src/zed2i_moveby_targetobj1124IK.py^M'
echo '====== THEMIS headmove ======'

