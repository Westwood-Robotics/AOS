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
LOCAL_DIR="$(cd "$ROOT_DIR/../Body Jetson/THEMIS/THEMIS" && pwd)/"
DDS_XML_FILE="$(cd "$LOCAL_DIR/../.." && pwd)/cyclone_dds.xml"

# shellcheck source=settings.conf
source "$ROOT_DIR/settings.conf"
BODY_ADDRESS="${BODY_USER}@${BODY_IP}"

echo ""
echo -e "${YELLOW}==========================================${NC}"
echo -e "${YELLOW}         UPDATING BODY JETSON             ${NC}"
echo -e "${YELLOW}==========================================${NC}"
echo ""

sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" \
  "rm -rf -- \"${BODY_HOMEDIR}/THEMIS/THEMIS\" && mkdir -p -- \"${BODY_HOMEDIR}/THEMIS/THEMIS\""
sshpass -p "${BODY_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$DDS_XML_FILE" "$BODY_ADDRESS:$BODY_HOMEDIR/cyclone_dds.xml"

log_info "Create map and data directory on $BODY_ADDRESS..."
sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" "mkdir -p $BODY_HOMEDIR/map/"
sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" "mkdir -p $BODY_HOMEDIR/data/"


log_warn "1. Syncing BODY files to $BODY_ADDRESS..."
sshpass -p "${BODY_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$LOCAL_DIR/" "$BODY_ADDRESS:$BODY_HOMEDIR/THEMIS/THEMIS/"

log_warn "2. Running scripts/setup.sh on $BODY_ADDRESS..."
REMOTE_SCRIPT="${BODY_HOMEDIR}/THEMIS/THEMIS/scripts/setup.sh"
sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" "bash ${REMOTE_SCRIPT}"

echo ""
echo -e "${GREEN}==========================================${NC}"
echo -e "${GREEN}        BODY JETSON UPDATE FINISHED       ${NC}"
echo -e "${GREEN}==========================================${NC}"
echo ""
