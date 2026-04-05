#!/bin/bash
set -e

LOCAL_DIR="$(cd "$(dirname "$0")/../Head Jetson/THEMIS/THEMIS" && pwd)/"
SERVER_ADDRESS="nvidia@192.168.0.12"

SERVER_DIR="/home/nvidia/THEMIS/THEMIS/"

 
echo '================ UPDATING HEAD JETSON ================ '
echo ''

ssh "$SERVER_ADDRESS" "mkdir -p $SERVER_DIR"

rsync -avP "$LOCAL_DIR/" "$SERVER_ADDRESS:$SERVER_DIR"

ssh "$SERVER_ADDRESS" "bash -s" <<EOF
 	set -e

	cd $SERVER_DIR
	chmod +x scripts/setup.sh
	chmod +x scripts/auto_navigation.sh
	chmod +x scripts/restart_zed2i.sh
	chmod +x scripts/start_camera.sh

	./scripts/setup.sh

EOF

echo '================ UPDATE HEAD JETSON FINISHED ================ '
echo ''