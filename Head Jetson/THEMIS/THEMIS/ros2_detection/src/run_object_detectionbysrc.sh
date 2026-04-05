#!/bin/bash

source ~/.bashrc
# export DISPLAY=:0
source /opt/ros/humble/setup.bash
sleep 10
sudo systemctl restart start_click_to_map.service
#ros2 run object_detection object_obb_detection1104  --yolo_v8_checkpoint /home/nvidia/ros2_detection/weights/obb_1111.engine  --obj_list_v8 "blue can,green can,red can,green fire extinguisher,red fire extinguisher"
#python3  /home/nvidia/ros2_detection/src/object_obb_detection1114.py  --yolo_v8_checkpoint /home/nvidia/ros2_detection/weights/obb_1127.engine  --obj_list_v8 "blue can,green can,red can,green fire extinguisher,red fire extinguisher"
screen -S detection -X quit
screen -dmS detection
screen -S detection -X screen -t track
screen -S detection -X screen -t headmove
screen -S detection -X screen -t detect
#screen -S detection -X screen -t memory
sleep 1
screen -S detection -p detect  -X stuff 'source /opt/ros/humble/setup.bash^M'
screen -S detection -p detect  -X stuff 'python3  /home/nvidia/THEMIS/THEMIS/ros2_detection/src/object_obb_detection0113.py  --yolo_v8_checkpoint /home/nvidia/ros2_detection/weights/obb_new.engine ^M'
echo '====== THEMIS object_detection ======'
sleep 1

screen -S detection -p track  -X stuff 'python3 /home/nvidia/THEMIS/THEMIS/ros2_detection/src/object_obb_track0123.py^M'
echo '====== THEMIS object_track ======'

screen -S detection -p headmove  -X stuff 'python3  /home/nvidia/THEMIS/THEMIS/ros2_detection/src/zed2i_moveby_targetobj1124IK.py^M'
echo '====== THEMIS headmove ======'
#screen -S detection -p memory  -X stuff 'python3  /home/nvidia/ros2_detection/src/object_obb_memory1222.py^M'
