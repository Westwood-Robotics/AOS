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

# read config
cd /home/themis/THEMIS/THEMIS
output=`python3 -m Play.config`
config=(${output// / })
simulation=${config[0]}
if [ $simulation = "True" ]
then
  echo $'\e[31mERROR: WRONG SETTING OF Play/config.py!\e[0m'
  exit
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

# reset thread status
screen -S themis -p sense -X stuff 'python3 -m Startup.reset_memory^M'

# run_bear
echo $'\e[31mATTENTION: Press ENTER to start BEAR control! BEAR LED will be on!\e[0m'
kill -19 $(pgrep bootup)
screen -S themis -p bear_right_leg  -X stuff 'python3 -m Startup.run_bear^M'
screen -S themis -p bear_left_leg   -X stuff 'python3 -m Startup.run_bear^M'
screen -S themis -p bear_right_arm  -X stuff 'python3 -m Startup.run_bear^M'
screen -S themis -p bear_left_arm   -X stuff 'python3 -m Startup.run_bear^M'
screen -S themis -p bear_head       -X stuff 'python3 -m Startup.run_bear^M'
screen -S themis -p fts_right_hand  -X stuff 'python3 -m Startup.run_fts^M'
screen -S themis -p fts_left_hand   -X stuff 'python3 -m Startup.run_fts^M'
sleep 1s
screen -S themis -p bear_right_leg  -X stuff 'rl^M'
screen -S themis -p bear_left_leg   -X stuff 'll^M'
screen -S themis -p bear_right_arm  -X stuff 'ra^M'
screen -S themis -p bear_left_arm   -X stuff 'la^M'
screen -S themis -p bear_head       -X stuff 'h^M'
screen -S themis -p fts_right_hand  -X stuff 'rh^M'
screen -S themis -p fts_left_hand   -X stuff 'lh^M'
sleep 2s
echo '====== Actuator Control Online ======'
echo ''

# initialize
echo $'\e[31mATTENTION: Press START to initialize THEMIS! Limbs will move!\e[0m'
kill -19 $(pgrep bootup)
screen -S themis -p auxiliary -X stuff 'python3 -m Play.Others.initialize_from_chair^M'
sleep 2s
echo '====== THEMIS Initialized ======'
echo ''

# sense
echo $'\e[31mATTENTION: Place THEMIS on the ground! Press ENTER to start THEMIS sense!\e[0m'
kill -19 $(pgrep bootup)
screen -S themis -p sense -X stuff 'python3 -m Startup.run_sense^M'
sleep 1s
echo '====== THEMIS Sense Online ======'
echo ''

# estimation
echo $'\e[31mATTENTION: Press Enter to start estimation! Wait until arms move!\e[0m'
# kill -19 $(pgrep bootup)
screen -S themis -p estimation -X stuff 'python3 -m Startup.run_estimation^M'
sleep 2s
echo '====== State Estimation Online ======'
echo ''

# navigation_manager
screen -S themis -p navigation_manager -X stuff 'source ~/.bashrc && python3 -m Play.Navigation.navigation_manager^M'
#echo '====== Odom fusion Online ======'
#echo ''

# control
screen -S themis -p control -X stuff 'python3 -m Play.Control.control_manager^M'
# screen -S themis -p control -X stuff 'Play/Control/control_manager^M'
sleep 1s
echo $'\e[31mATTENTION: Press ENTER to start whole-body control! THEMIS may twitch a bit!\e[0m'
kill -19 $(pgrep bootup)
sleep 1s
screen -S themis -p control -X stuff 'y^M'
echo '====== Whole-Body Control Online ======'
echo ''

# locomotion
echo $'\e[31mATTENTION: Press ENTER to start locomotion planner! THEMIS will rise a bit!\e[0m'
kill -19 $(pgrep bootup)
screen -S themis -p locomotion_manager -X stuff 'python3 -m Play.Locomotion.locomotion_manager^M'
sleep 1s
screen -S themis -p locomotion_planner -X stuff 'python3 -m Play.Locomotion.locomotion_planner^M'
sleep 1s
echo '====== Locomotion Planner Online ======'
echo ''

# manipulation
# echo $'\e[31mATTENTION: Press ENTER to start manipulation planner!\e[0m'
# kill -19 $(pgrep bootup)

screen -S themis -p manipulation -X stuff 'PYTHONPATH=$PWD:$PYTHONPATH Play/Manipulation/manipulation_manager^M'
# screen -S themis -p manipulation -X stuff 'python3 -m Play.Manipulation.manipulation_manager^M'
screen -S themis -p manip_state -X stuff 'python3 -m Play.Manipulation.manipulation_state^M'
screen -S themis -p gripper     -X stuff 'python3 -m Play.Manipulation.gripper_manager^M'
echo '====== Manipulation Planner Online ======'
echo ''

# command
echo $'\e[31mATTENTION: Press ENTER to enter cockpit!\e[0m'
# kill -19 $(pgrep bootup)
# screen -S themis -p command -X stuff 'python3 -m Play.Command.command_manager^M'
screen -S themis -p command -X stuff 'python3 -m Play.Navigation.command_manager^M'
sleep 1s
echo '====== User Command Online ======'
echo ''

# posture
# screen -S themis -p posture -X stuff 'python3 -m Play.Others.posture^M'
# sleep 1s
# echo '====== Posture Online ======'
# echo ''
