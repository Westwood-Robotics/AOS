#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 29, 2023"
__update__    = "November 21, 2025"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT


# nvidia
sshpass -p nvidia ssh nvidia@192.168.0.12 'echo nvidia | sudo -kS shutdown -h now'
sshpass -p nvidia ssh nvidia@192.168.0.13 'echo nvidia | sudo -kS shutdown -h now'

# ser7
echo themis | sudo -kS shutdown -h now