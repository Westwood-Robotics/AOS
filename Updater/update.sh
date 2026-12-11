#!/bin/bash
set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'
CYAN='\033[0;36m'
BLUE='\033[0;34m'

echo -e "${CYAN}==========================================${CYAN}"
echo -e "${CYAN}         v0.4.0 UPDATER STARTING          ${CYAN}"
echo -e "${CYAN}==========================================${CYAN}"

chmod +x bash/head.sh
./bash/head.sh

chmod +x bash/body.sh
./bash/body.sh

chmod +x bash/main_pc.sh
./bash/main_pc.sh
 

echo ""
echo -e "${GREEN}==========================================${GREEN}"
echo -e "${GREEN}       AOS v0.4.0 UPDATE FINISHED!        ${GREEN}"
echo -e "${GREEN}==========================================${GREEN}"
echo ""
