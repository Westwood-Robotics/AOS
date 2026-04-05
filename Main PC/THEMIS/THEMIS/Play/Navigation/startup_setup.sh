#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT


sleep 5s

cd /home/themis/THEMIS/THEMIS

python3 -m Play.Navigation.memory_manager

echo '====== Navigation Shared Memory Created ======'
echo ''

screen -S themis -X screen -t memory_pub

screen -S themis -X screen -t themis_handle

screen -S themis -X screen -t urdf_pub

screen -S themis -p memory_pub -X stuff 'source ~/.bashrc && ros2 run shared_memory_publisher shared_memory_publisher_node^M'

screen -S themis -p themis_handle -X stuff 'source ~/.bashrc && ros2 launch themis_navigation themis_handle.launch.py^M'

screen -S themis -p urdf_pub -X stuff 'source ~/.bashrc && ros2 launch th02_a7_description rsp.launch.py^M'