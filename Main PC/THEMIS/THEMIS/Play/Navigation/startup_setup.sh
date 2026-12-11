#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "Sep 16, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT


sleep 10s

cd /home/themis/THEMIS/THEMIS

python3 -m Play.Navigation.memory_manager

echo '====== Navigation Shared Memory Created ======'
echo ''

screen -S themis -X screen -t memory_pub

screen -S themis -X screen -t navigation_manager

#publish info from shm to ros
screen -S themis -p memory_pub   -X stuff 'source /home/themis/.bashrc && python3 -m Play.Navigation.memory_pub^M'
