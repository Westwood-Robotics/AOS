#!/bin/bash

USER_HOME="/home/themis"

source $USER_HOME/.bashrc
source /opt/ros/humble/setup.bash
sleep 10s

export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/1000

exec /usr/bin/node $USER_HOME/THEMIS/THEMIS/Beta/server/node-video/app.js
