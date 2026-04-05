#!/bin/bash
<< 'COMMENT'
__author__    = "sjj"
__email__     = "jshen@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 18, 2025"
__update__    = "Februay 25, 2026"
__project__   = "THEMIS"
__version__   = "0.2.4"
__status__    = "Internal"
COMMENT


sleep 20s

#pactl set-default-sink $(pactl list short sinks | grep "Yundea_Technology_Yundea_M1066" | awk '{print $2}')
SINK_NAME=$(pactl list short sinks | grep "Yundea_Technology_Yundea_M1066" | awk '{print $2}' | head -n 1)

# check device
if [ -n "$SINK_NAME" ]; then
    echo "get device: $SINK_NAME"
    pactl set-default-sink "$SINK_NAME"
    echo "set default device successfully"
else
    echo "device 'Yundea_Technology_Yundea_M1066' not found!"
fi

echo nvidia | sudo -S ifconfig eno1 multicast
echo nvidia | sudo -S route add -net 224.0.0.0 netmask 240.0.0.0 dev eno1

cd /home/nvidia/THEMIS/THEMIS/Action_with_Audio_LCM

pkill screen

screen -dmS jetson

screen -S jetson -X screen -t audio

screen -S jetson -X screen -t point

screen -S jetson -X screen -t apf

screen -S jetson -p audio -X stuff 'python3 -m Startup.Subscriber.run_subscriber^M'

screen -S jetson -p apf -X stuff 'source ~/.bashrc && ros2 run apf_teleop apf_teleop_node'

screen -S jetson -p point -X stuff 'python3 -m Startup.Subscriber.point_cloud_cut^M'

echo nvidia | sudo -S systemctl restart run-object-detection.service
