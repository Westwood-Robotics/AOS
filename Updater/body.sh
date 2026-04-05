#!/bin/bash
set -e

LOCAL_DIR="/home/themis/themis-jianqi/AOS-repos/AOS.dev/Body Jetson/THEMIS/THEMIS/"
#SERVER_ADDRESS="themis@192.168.1.123"
SERVER_ADDRESS="nvidia@192.168.0.13"

SERVER_DIR="/home/nvidia/THEMIS/THEMIS/"

echo '================ UPDATING BODY ================ '
echo ''
	
ssh "$SERVER_ADDRESS" "mkdir -p $SERVER_DIR"

rsync -avP "$LOCAL_DIR/" "$SERVER_ADDRESS:$SERVER_DIR/"

ssh "$SERVER_ADDRESS" "bash -s" <<EOF
  set -e

  cd $SERVER_DIR
  chmod +x scripts/setup.sh
  chmod +x scripts/restart_zedxm.sh
  chmod +x scripts/start_zedxm.sh

  ./scripts/setup.sh

EOF

echo '================ BODY UPDATER FINISHED ================ '
echo ''
