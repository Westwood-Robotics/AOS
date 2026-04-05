#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 24, 2025"
__update__    = "September 24, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT


sleep 1s

# go to folder
cd /home/themis/THEMIS/THEMIS

# create shared memory
python3 -m Play.Manipulation.memory_manager
echo '====== Manipulation Shared Memory Created ======'
echo ''

# create a window named 'grasp'
screen -S themis -X screen -t grasp
# screen -S themis -p grasp -X stuff 'ros2 run detection_sharememory pubilshsharememory^M'
# echo '====== THEMIS GRASP POINTS Online ======'
# echo ''

sleep 1s