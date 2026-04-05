#!/bin/bash
set -e

<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT


GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

log_info() { echo -e "${GREEN}[INFO] $(date +'%Y-%m-%d %H:%M:%S') - $1${NC}"; }
log_warn() { echo -e "${YELLOW}[WARN] $1${NC}"; }
log_err() { echo -e "${RED}[ERROR] $1${NC}"; }

echo "===================================================="
log_info "Starting AOS Updater v0.2.4"
log_info "Project: AOS | Update Date: Feb 25, 2026"
echo "===================================================="

#cd $HOME/THEMIS/THEMIS/Beta/scripts
#chmod +x *.sh
find $HOME/THEMIS/THEMIS/ -type f -name "*.sh" -exec chmod +x {} +

readonly PASSWORD=themis

# debian packages installation
log_info "Step 1: Installing new debian packages..."
if [ -d "$HOME/THEMIS/THEMIS/Beta/packages/" ]; then
    cd $HOME/THEMIS/THEMIS/Beta/packages/
    # check result
    if echo $PASSWORD | sudo -S dpkg -i *.deb; then
        log_info "Debian packages installed successfully."
    else
        log_err "Failed to install some debian packages!"
    fi
else
    log_warn "Directory ~/THEMIS/THEMIS/Beta/packages/ not found, skipping deb installation."
fi

# replace startup services
log_info "Step 2: Updating systemd startup services..."
cd $HOME/THEMIS/THEMIS/Beta/startup_service/ || { log_err "Cannot enter ~/THEMIS/THEMIS/Beta/startup_service/"; exit 1; }

# print services name
log_info "Copying: $(ls *.service | xargs)"
echo $PASSWORD | sudo -S cp *.service /etc/systemd/system/
echo $PASSWORD | sudo -S cp *.timer /etc/systemd/system/
echo $PASSWORD | sudo -S systemctl daemon-reload 
log_info "Systemd daemon reloaded."

