#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 28, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT

# read config
output=`python3 -m Play.config`
config=(${output// / })
simulation=${config[0]}
gamepad=${config[1]}
estimation=${config[2]}
if [ $simulation != "True" ]
then
  echo $'\e[31mERROR: WRONG SETTING OF Play/config.py!\e[0m'
  exit
fi

# reset shared memory
python3 -m Startup.reset_memory
# python3 -m Startup.memory_manager
# python3 -m Play.Navigation.memory_manager
# python3 -m Play.Manipulation.memory_manager
echo '====== Shared Memory Reset ======'
echo ''
sleep 1s

# delete all the existing screens if any
pkill screen

# create a background screen named 'themis'
screen -d -m -S themis

# create windows
screen -S themis -X screen -t gamepad
screen -S themis -X screen -t simulation
screen -S themis -X screen -t estimation
screen -S themis -X screen -t control
screen -S themis -X screen -t locomotion_manager
screen -S themis -X screen -t locomotion_planner
screen -S themis -X screen -t manipulation
screen -S themis -X screen -t command
screen -S themis -X screen -t data
screen -S themis -X screen -t posture
screen -S themis -X screen -t gui
# sleep 1s

# run gazebo
screen -S themis -p simulation -X stuff 'python3 -m Startup.run_simulation^M'
sleep 3s
echo "====== Gazebo Online ======"
echo ""

# run estimation
# if [ $estimation = "True" ]
# then
screen -S themis -p estimation -X stuff 'python3 -m Startup.run_estimation^M'
sleep 1s
echo "====== Estimation Online ======"
echo ""
# fi

# run whole-body control
screen -S themis -p control -X stuff 'python3 -m Play.Control.control_manager^M'
# screen -S themis -p control -X stuff 'Play/Control/control_manager^M'
sleep 1s
echo "====== Whole-Body Control Online ======"
echo ""

# run locomotion planner
# sleep 5s
screen -S themis -p locomotion_manager -X stuff 'python3 -m Play.Locomotion.locomotion_manager^M'
sleep 1s
screen -S themis -p locomotion_planner -X stuff 'python3 -m Play.Locomotion.locomotion_planner^M'
# screen -S themis -p locomotion -X stuff 'python3 -m Play.Locomotion.locomotion_manager^M'
# screen -S themis -p locomotion -X stuff 'Play/Locomotion/locomotion_manager^M'
sleep 1s
echo "====== Locomotion Planner Online ======"
echo ""

# # run manipulation planner
# # sleep 3s
# screen -S themis -p manipulation -X stuff 'python3 -m Play.Manipulation.manipulation_manager^M'
# # screen -S themis -p manipulation -X stuff 'Play/Manipulation/manipulation_manager^M'
# sleep 1s
# echo "====== Manipulation Planner Online ======"
# echo ""

# run command
screen -S themis -p command -X stuff 'python3 -m Play.Command.command_manager^M'
sleep 1s
echo "====== User Command Online ======"
echo ""

# # run gamepad
# if [ $gamepad = "True" ]
# then
#   screen -S themis -p gamepad -X stuff 'python3 -m Startup.run_gamepad^M'
#   # sleep 1s
#   echo "====== Gamepad Online ======"
#   echo ""
# fi

# run posture
# screen -S themis -p posture -X stuff 'python3 -m Play.Others.posture^M'
# sleep 1s
# echo "====== Posture Online ======"
# echo ""

# record data
screen -S themis -p data -X stuff 'python3 -m Util.data_record^M'
# sleep 1s

# run gui
# screen -S themis -p gui -X stuff 'python3 -m Startup.run_gui^M'
# sleep 1s
# echo "====== GUI Online ======"
# echo ""


input="n"
while [ $input != "y" ]
do
  echo -ne "Entering Cockpit .\033[0K\r"
  sleep 0.3s
  echo -ne "Entering Cockpit ..\033[0K\r"
  sleep 0.3s
  echo -ne "Entering Cockpit ...\033[0K\r"
  sleep 0.3s
  screen -r themis -p command
  sleep 0.2s
  read -p "Exit? (y/n)" input
done

# terminate
screen -S themis -p data         -X stuff '^C'
screen -S themis -p gamepad      -X stuff '^C'
screen -S themis -p simulation   -X stuff '^C'
screen -S themis -p estimation   -X stuff '^C'
screen -S themis -p control      -X stuff '^C'
screen -S themis -p locomotion   -X stuff '^C'
screen -S themis -p manipulation -X stuff '^C'
screen -S themis -p command      -X stuff '^C'
sleep 2s

# delete the screen
pkill screen