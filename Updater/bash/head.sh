#!/usr/bin/env bash

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color
CYAN='\033[0;36m'
BLUE='\033[0;34m'

log_info() { echo -e "${GREEN}[INFO] $(date +'%Y-%m-%d %H:%M:%S') - $1${NC}"; }
log_warn() { echo -e "${YELLOW}[WARN] $1${NC}"; }
log_err() { echo -e "${RED}[ERROR] $1${NC}"; }

set -e

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LOCAL_DIR="$(cd "$ROOT_DIR/../Head Jetson/THEMIS/THEMIS" && pwd)/"
DDS_XML_FILE="$(cd "$LOCAL_DIR/../.." && pwd)/cyclone_dds.xml"
IAMGES_FILE="$(cd "$LOCAL_DIR/../.." && pwd)/createimages.py"
# shellcheck source=settings.conf
source "$ROOT_DIR/settings.conf"
HEAD_ADDRESS="${HEAD_USER}@${HEAD_IP}"


echo ""
echo -e "${YELLOW}==========================================${NC}"
echo -e "${YELLOW}         UPDATING HEAD JETSON             ${NC}"
echo -e "${YELLOW}==========================================${NC}"
echo ""

sshpass -p "${HEAD_PASS}" ssh -o StrictHostKeyChecking=no "${HEAD_ADDRESS}" \
  "rm -rf -- \"${HEAD_HOMEDIR}/THEMIS/THEMIS\" && mkdir -p -- \"${HEAD_HOMEDIR}/THEMIS/THEMIS\""
sshpass -p "${HEAD_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$DDS_XML_FILE" "$HEAD_ADDRESS:$HEAD_HOMEDIR/cyclone_dds.xml"
sshpass -p "${HEAD_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$IAMGES_FILE" "$HEAD_ADDRESS:$HEAD_HOMEDIR/createimages.py"


log_warn "1. Syncing HEAD files to $HEAD_ADDRESS..."
sshpass -p "${HEAD_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$LOCAL_DIR/" "$HEAD_ADDRESS:$HEAD_HOMEDIR/THEMIS/THEMIS/"

log_warn "2. Running scripts/setup.sh on $HEAD_ADDRESS..."
REMOTE_SCRIPT="${HEAD_HOMEDIR}/THEMIS/THEMIS/scripts/setup.sh"
sshpass -p "${HEAD_PASS}" ssh -o StrictHostKeyChecking=no "${HEAD_ADDRESS}" "bash ${REMOTE_SCRIPT}"

echo ""
echo -e "${GREEN}==========================================${NC}"
echo -e "${GREEN}        HEAD JETSON UPDATE FINISHED       ${NC}"
echo -e "${GREEN}==========================================${NC}"
echo ""
