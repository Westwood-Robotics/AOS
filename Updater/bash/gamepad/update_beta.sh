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
SERVICE_DIR="$GAMEPAD_DIR/cmd/service"
INSTALL_DIR="$GAMEPAD_DIR/release"

PKG_FILE=$(ls "$INSTALL_DIR" | grep -E "^node-ros-.*\.tgz$" | head -n 1)
PKG_FILE_VIDEO=$(ls "$INSTALL_DIR" | grep -E "^node-video-.*\.tgz$" | head -n 1)



# 4. 执行远程同步
log_info "Deploying node-ros/node-video file to ${NUC_ADDRESS}..."

sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "rm -f ${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/node-ros*.tgz"
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" "$INSTALL_DIR/$PKG_FILE" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/"

sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "rm -f ${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/node-video*.tgz"
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" "$INSTALL_DIR/$PKG_FILE_VIDEO" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/"

sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" "$INSTALL_DIR/run_ui" "${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Startup/run_ui"

log_info "Deploying node js env file to ${NUC_ADDRESS}..."
NODE_TAR="$INSTALL_DIR/node-v22.22.3-linux-x64.tar.xz"
NUC_SERVER_DIR="${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server"
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" "$NODE_TAR" "${NUC_ADDRESS}:${NUC_SERVER_DIR}/"

log_info "Uploading deb packages to ${NUC_ADDRESS}:${NUC_HOMEDIR}..."
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" \
	"$GAMEPAD_DIR/packages/"*.deb \
	"${NUC_ADDRESS}:${NUC_HOMEDIR}/"

log_info "Installing deb packages on ${NUC_ADDRESS}..."
for deb_file in "$GAMEPAD_DIR/packages/"*.deb; do
	deb_name="$(basename "$deb_file")"
	log_info "Installing $deb_name on ${NUC_ADDRESS}..."
	printf '%s\n' "${NUC_PASS}" | sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" \
		"sudo -S dpkg -i '${NUC_HOMEDIR}/$deb_name' && rm -f '${NUC_HOMEDIR}/$deb_name'"
done


log_info "Deploying replay runtime to ${NUC_ADDRESS}..."
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "mkdir -p ${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/Log ${NUC_HOMEDIR}/THEMIS/THEMIS/Startup"
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" \
	"$GAMEPAD_DIR/replay/server.py" \
	"$GAMEPAD_DIR/replay/h5_provider.py" \
	"$GAMEPAD_DIR/replay/replay_engine.py" \
	"${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/Log/"
sshpass -p "${NUC_PASS}" rsync -avcP -e "ssh -o StrictHostKeyChecking=no" \
	"$GAMEPAD_DIR/replay/shared_memory_logger.py" \
	"${NUC_ADDRESS}:${NUC_HOMEDIR}/THEMIS/THEMIS/Startup/shared_memory_logger.py"