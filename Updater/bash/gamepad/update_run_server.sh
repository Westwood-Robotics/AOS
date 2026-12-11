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

REMOTE_SCRIPT="${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/server/deploy.sh"

log_info "Run deploy.sh on $NUC_ADDRESS..."
sshpass -p "${NUC_PASS}" ssh -o StrictHostKeyChecking=no "${NUC_ADDRESS}" "bash ${REMOTE_SCRIPT}"
