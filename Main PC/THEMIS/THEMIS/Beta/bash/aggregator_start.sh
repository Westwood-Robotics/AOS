#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT

source /home/themis/.bashrc
source /opt/ros/humble/setup.bash
#source ~/ros2_ws/install/setup.bash

export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/1000

exec /usr/bin/node /home/themis/THEMIS/THEMIS/Beta/server/node-ros/src/aggregator/index.js
