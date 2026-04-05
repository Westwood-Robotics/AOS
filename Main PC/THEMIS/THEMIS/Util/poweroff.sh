#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 29, 2023"
__update__    = "November 21, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT


# nvidia
sshpass -p nvidia ssh nvidia@192.168.0.12 'echo nvidia | sudo -S shutdown -h now'
sshpass -p nvidia ssh nvidia@192.168.0.13 'echo nvidia | sudo -S shutdown -h now'

# terminate threads
for i in $(seq 1 10)
do
  screen -S themis -p bear_right_leg -X stuff '^C'
  screen -S themis -p bear_left_leg  -X stuff '^C'
  screen -S themis -p bear_right_arm -X stuff '^C'
  screen -S themis -p bear_left_arm  -X stuff '^C'
  screen -S themis -p bear_head      -X stuff '^C'
  screen -S themis -p dxl_right_hand -X stuff '^C'
  screen -S themis -p dxl_left_hand  -X stuff '^C'
  screen -S themis -p sense          -X stuff '^C'
  screen -S themis -p estimation     -X stuff '^C'
  screen -S themis -p control        -X stuff '^C'
  screen -S themis -p locomotion     -X stuff '^C'
  screen -S themis -p grasp          -X stuff '^C'
  screen -S themis -p manipulation   -X stuff '^C'
  screen -S themis -p command        -X stuff '^C'
  screen -S themis -p data           -X stuff '^C'
  screen -S themis -p posture        -X stuff '^C'
  screen -S themis -p auxiliary      -X stuff '^C'
  screen -S themis -p zed            -X stuff '^C'
  sleep 0.1s
done

# ser7
echo themis | sudo -S shutdown -h now