#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "March 23, 2026"
__update__    = "September 16, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT


sleep 1s

# go to folder
cd /home/themis/THEMIS/THEMIS

# create shared memory
python3 -m Play.Manipulation.memory_manager
echo '====== Manipulation Shared Memory Created ======'
echo ''

# sleep 1s