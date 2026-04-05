#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "October 16, 2025"
__update__    = "October 16, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT


sleep 1s

# go to folder
cd /home/themis/THEMIS/THEMIS

# create a window named 'ui'
screen -S themis -X screen -t ui

# run ui
screen -S themis -p ui -X stuff 'Startup/run_ui --port=5000^M'
echo '====== THEMIS UI Online ======'
echo ''

sleep 1s