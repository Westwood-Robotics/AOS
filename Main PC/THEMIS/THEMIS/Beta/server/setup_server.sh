#!/bin/bash
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

log_info() { echo -e "${GREEN}[INFO] $(date +'%Y-%m-%d %H:%M:%S') - $1${NC}"; }
log_warn() { echo -e "${YELLOW}[WARN] $1${NC}"; }
log_err() { echo -e "${RED}[ERROR] $1${NC}"; }

log_info "Unpack and install gamepad server...."

readonly PASSWORD=themis


GAMEPAD_SERVER_DIR="$HOME/THEMIS/THEMIS/Beta/server"
GAMEPAD_FILE="gamepad-server-0.2.4_001.tgz"

if [ -f "$GAMEPAD_SERVER_DIR/$GAMEPAD_FILE" ]; then
    if tar -xzf "$GAMEPAD_SERVER_DIR/$GAMEPAD_FILE" -C "$GAMEPAD_SERVER_DIR"; then
        log_info "Extraction Server file successful."
    else
        log_err "Extraction Server file failed!"
        exit 1
    fi
else
    log_warn "Directory $GAMEPAD_SERVER_DIR/$GAMEPAD_FILE not found, skipping gamepad installation."
fi

cd "$GAMEPAD_SERVER_DIR" || exit

if [ -d "package" ]; then
    rm -rf node-ros
    mv package node-ros
fi

cd "$GAMEPAD_SERVER_DIR/node-ros" || exit
rm -rf bash

# generate .env file for node app
RAW_VALUE=$(grep "export ROS_DOMAIN_ID=" ~/.bashrc | cut -d'=' -f2 | tr -d '"' | tr -d "'")

if [ -z "$RAW_VALUE" ]; then
    echo "ERROR: ROS_DOMAIN_ID not found in .bashrc"
    exit 1
fi

ROS_ID=$((10#$RAW_VALUE))

echo "NUC_ADDRESS=192.168.0.${ROS_ID}1" > .env
echo "BODY_ADDRESS=192.168.0.${ROS_ID}3" >> .env
echo "JETSON_ADDRESS=192.168.0.${ROS_ID}2" >> .env

echo "ROS_DOMAIN_ID: $ROS_ID"
echo "Generated .env file with content:"
cat .env

log_info "Regenerating ROS messages (Required for rclnodejs),this takes a bit of time...."

# Source ROS environment
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi

#./node_modules/rclnodejs-cli/index.js generate-ros-messages

log_info "Restarting Server..."

echo $PASSWORD | sudo -S systemctl restart aggregator_api.service

log_info "Server update complete"