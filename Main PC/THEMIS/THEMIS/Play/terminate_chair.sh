#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 29, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT


read -p $'\e[31mATTENTION: Press ENTER to terminate!\e[0m'

# finalize
screen -S themis -p auxiliary -X stuff 'python3 -m Play.Others.finalize_to_chair^M'
sleep 10s
echo "====== Finalization Finished ======"
echo ""

# terminate bootup
if pgrep bootup
then kill -9 $(pgrep bootup)
fi

if pgrep bootup_gamepad
then kill -9 $(pgrep bootup_gamepad)
fi

# terminate threads
for i in $(seq 1 10)
do
  screen -S themis -p bear_right_leg -X stuff '^C'
  screen -S themis -p bear_left_leg  -X stuff '^C'
  screen -S themis -p bear_right_arm -X stuff '^C'
  screen -S themis -p bear_left_arm  -X stuff '^C'
  screen -S themis -p bear_head      -X stuff '^C'
  screen -S themis -p fts_right_hand -X stuff '^C'
  screen -S themis -p fts_left_hand  -X stuff '^C'
  screen -S themis -p sense          -X stuff '^C'
  screen -S themis -p estimation     -X stuff '^C'
  screen -S themis -p control        -X stuff '^C'
  screen -S themis -p locomotion_manager -X stuff '^C'
  screen -S themis -p locomotion_planner -X stuff '^C'
  screen -S themis -p grasp          -X stuff '^C'
  screen -S themis -p manipulation   -X stuff '^C'
  screen -S themis -p gripper        -X stuff '^C'
  screen -S themis -p manip_state    -X stuff '^C'
  screen -S themis -p command        -X stuff '^C'
  screen -S themis -p data           -X stuff '^C'
  screen -S themis -p posture        -X stuff '^C'
  screen -S themis -p auxiliary      -X stuff '^C'
  screen -S themis -p odom           -X stuff '^C'
  sleep 0.1s
done
