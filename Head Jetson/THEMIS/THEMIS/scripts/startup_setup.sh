#!/bin/bash
<< 'COMMENT'
__author__    = "WestwoodRobotics"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 18, 2025"
__update__    = "Sep 21, 2026"
__project__   = "THEMIS"
__version__   = "0.4.0"
__status__    = "Product"
COMMENT


export USER=nvidia
export HOME=/home/nvidia
export XDG_RUNTIME_DIR=/run/user/$(id -u nvidia)
export PULSE_SERVER=unix:${XDG_RUNTIME_DIR}/pulse/native

sleep 2s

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

echo nvidia | sudo -S jetson_clocks --fan

cd /home/nvidia/THEMIS/THEMIS/Action_with_Audio_LCM

screen -S jetson -X quit

screen -dmS jetson

screen -S jetson -X screen -t speak

screen -S jetson -X screen -t apf

screen -S jetson -X screen -t zed

screen -S jetson -X screen -t urdf

screen -S jetson -X screen -t detection

screen -S jetson -p speak -X stuff 'python3 -m Startup.Subscriber.run_subscriber^M'

#screen -S jetson -p apf -X stuff 'source /home/nvidia/.bashrc && ros2 run apf_teleop apf_teleop_node^M'

#screen -S jetson -p gpu -X stuff 'source /home/nvidia/.bashrc && ros2 run jetson_gpu_encoder gpu_compressor_node^M'

screen -S jetson -p zed -X stuff 'source /home/nvidia/.bashrc && ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i camera_name:=zed2i namespace:=zed2i^M'

screen -S jetson -p urdf -X stuff 'source /home/nvidia/.bashrc && ros2 launch th02_a7_description rsp.launch.py^M'

screen -S jetson -p detection -X stuff 'source /home/nvidia/.bashrc && bash /home/nvidia/THEMIS/THEMIS/ros2_detection/src/run_object_detection.sh^M'

