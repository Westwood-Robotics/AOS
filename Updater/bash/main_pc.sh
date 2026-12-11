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
LOCAL_DIR="$(cd "$ROOT_DIR/../Main PC/THEMIS/THEMIS" && pwd)/"
DDS_XML_FILE="$(cd "$LOCAL_DIR/../.." && pwd)/cyclone_dds.xml"

# shellcheck source=settings.conf
source "$ROOT_DIR/settings.conf"
NUC_ADDRESS="${NUC_USER}@${NUC_IP}"


echo ""
echo -e "${YELLOW}=========================================${YELLOW}"
echo -e "${YELLOW}           START NUC UPDATE              ${YELLOW}"
echo -e "${YELLOW}=========================================${YELLOW}"
echo ""

# create THEMIS/THEMIS if not existed
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" \
  "rm -rf -- \"${NUC_HOMEDIR}/THEMIS/THEMIS\" && mkdir -p -- \"${NUC_HOMEDIR}/THEMIS/THEMIS\""
sshpass -p "${NUC_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$DDS_XML_FILE" "$NUC_ADDRESS:$NUC_HOMEDIR/cyclone_dds.xml"

log_warn "1. Syncing Main PC files to $NUC_ADDRESS..."
sshpass -p "${NUC_PASS}" rsync -rcvP --no-perms --no-owner --no-group --no-times -e "ssh -o StrictHostKeyChecking=no" "$LOCAL_DIR/" "$NUC_ADDRESS:$NUC_HOMEDIR/THEMIS/THEMIS/"

log_warn "2. Running scripts/setup.sh on $NUC_ADDRESS..."
REMOTE_SCRIPT="${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/scripts/setup.sh"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "bash ${REMOTE_SCRIPT}"

log_info "3. Update settings.conf to $NUC_ADDRESS..."
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$ROOT_DIR/settings.conf" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/settings.conf"

log_warn "4. Installing gamepad on $NUC_ADDRESS..."
GAMEPAD_SCRIPT="${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/deploy.sh"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "bash ${GAMEPAD_SCRIPT}"

echo ""
echo -e "${GREEN}==========================================${NC}"
echo -e "${GREEN}          NUC UPDATE FINISHED             ${NC}"
echo -e "${GREEN}==========================================${NC}"
echo ""
