#!/bin/bash
set -e

# local file destination
LOCAL_DIR=""$(cd "$(dirname "$0")/../Main PC/THEMIS/THEMIS" && pwd)/""

# server address 
SERVER_ADDRESS="themis@192.168.0.11"

SERVER_DIR="/home/themis/THEMIS/THEMIS/"


echo '================ UPDATING MAINPC ===================== '
echo ''

rsync -avP "$LOCAL_DIR/" "$SERVER_ADDRESS:$SERVER_DIR/"
 
ssh "$SERVER_ADDRESS" "bash -s" <<EOF
 	set -e

    cd $SERVER_DIR/Beta
	chmod +x scripts/setup.sh
	chmod +x server/setup_server.sh
	./scripts/setup.sh
	./server/setup_server.sh
EOF
 

echo '================ MAIN PC UPDATE FINISHED================ '
echo ''
