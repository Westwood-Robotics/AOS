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

GAMEPAD_DIR="$(cd "$ROOT_DIR/../Gamepad" && pwd)"
SERVICE_DIR="$GAMEPAD_DIR/cmd/service"


log_info "Update aggregator_api.service, log-cleaner.service and node_video.service to $NUC_ADDRESS systemd"

echo "========Move to the /tmp========"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$SERVICE_DIR/aggregator_api.service" "${NUC_ADDRESS}:/tmp/"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$SERVICE_DIR/log-cleaner.service" "${NUC_ADDRESS}:/tmp/"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$SERVICE_DIR/log-cleaner.timer" "${NUC_ADDRESS}:/tmp/"
sshpass -p "${NUC_PASS}" rsync -avc -e "ssh -o StrictHostKeyChecking=no" "$SERVICE_DIR/node_video.service" "${NUC_ADDRESS}:/tmp/"
echo ""

echo "========From /tmp to /systemd========"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no ${NUC_ADDRESS} "echo ${NUC_PASS} | sudo -S mv /tmp/aggregator_api.service /etc/systemd/system/"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no ${NUC_ADDRESS} "echo ${NUC_PASS} | sudo -S mv /tmp/log-cleaner.service /etc/systemd/system/"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no ${NUC_ADDRESS} "echo ${NUC_PASS} | sudo -S mv /tmp/log-cleaner.timer /etc/systemd/system/"
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no ${NUC_ADDRESS} "echo ${NUC_PASS} | sudo -S mv /tmp/node_video.service /etc/systemd/system/"
echo ""


echo "======================All file updated==============="