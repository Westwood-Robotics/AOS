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

ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
# shellcheck source=../../settings.conf
source "$ROOT_DIR/settings.conf"
NUC_ADDRESS="${NUC_USER}@${NUC_IP}"
HEAD_ADDRESS="${HEAD_USER}@${HEAD_IP}"
BODY_ADDRESS="${BODY_USER}@${BODY_IP}"
USER_HOME="${NUC_HOMEDIR}"

GAMEPAD_DIR="$(cd "$ROOT_DIR/../Gamepad_Backup" && pwd)"
BASH_DIR="$GAMEPAD_DIR/cmd/server_bash"

# -- Create database dir
log_info "Create database dir on $NUC_ADDRESS..."
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "mkdir -p $NUC_HOMEDIR/THEMIS/THEMIS/Beta/assets/PGM/"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "mkdir -p $NUC_HOMEDIR/THEMIS/THEMIS/Beta/assets/database/"

 # -- aggregator_start.sh
log_info "Update aggregator_start.sh to $NUC_ADDRESS..."
chmod +x "$BASH_DIR/aggregator_start.sh"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/aggregator_start.sh" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/bash/aggregator_start.sh"

 # -- node_video.sh
log_info "Update node_video.sh to $NUC_ADDRESS..."
chmod +x "$BASH_DIR/node_video.sh"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/node_video.sh" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/bash/node_video.sh"

# -- deploy.sh
log_info "Update gamepad server setup bash to $NUC_ADDRESS..."
chmod +x "$BASH_DIR/deploy.sh"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/setup_server.sh" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/deploy.sh"

# -- doctor.sh
# log_info "Update themis doctor bash to $NUC_ADDRESS..."
# chmod +x "$BASH_DIR/doctor.sh"
# sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/doctor.sh"  "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/scripts/doctor.sh"

# -- restart_dxl.sh
log_info "Update themis restart_dxl bash to $NUC_ADDRESS..."
chmod +x "$BASH_DIR/restart_dxl.sh"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/restart_dxl.sh"  "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/scripts/restart_dxl.sh"

# -- Create map/data dir on BODY
log_info "Create map and data directory on $BODY_ADDRESS..."
sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" "mkdir -p $BODY_HOMEDIR/map/"
sshpass -p "${BODY_PASS}" ssh -o StrictHostKeyChecking=no "${BODY_ADDRESS}" "mkdir -p $BODY_HOMEDIR/data/"

# -- mapping.sh
chmod +x "$BASH_DIR/mapping.sh"
sshpass -p "${BODY_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$BASH_DIR/mapping.sh" "${BODY_ADDRESS}:/home/nvidia/THEMIS/THEMIS/scripts/mapping.sh"

#-- settings.conf
log_info "Update settings.conf to $NUC_ADDRESS..."
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$ROOT_DIR/settings.conf" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/settings.conf"