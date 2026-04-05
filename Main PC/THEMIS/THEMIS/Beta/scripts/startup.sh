#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "November 29, 2023"
__update__    = "November 18, 2025"
__project__   = "AOS"
__version__   = "0.2.0"
__status__    = "Production"
COMMENT


source ~/.bashrc
export DISPLAY=:0

chmod +x /home/themis/THEMIS/THEMIS/Startup/startup_setup.sh
/home/themis/THEMIS/THEMIS/Startup/startup_setup.sh
