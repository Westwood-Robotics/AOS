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
log_info "Starting AOS Updater v0.4.0"
log_info "Project: AOS | Update Date: Feb 25, 2026"
echo "===================================================="

#cd $HOME/THEMIS/THEMIS/Beta/scripts
#chmod +x *.sh
find $HOME/THEMIS/THEMIS/ -type f -name "*.sh" -exec chmod +x {} +
chmod +x $HOME/THEMIS/THEMIS/Play/Manipulation/manipulation_manager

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
    if echo $PASSWORD | sudo -S pip install *.whl; then
        log_info "Python packages installed successfully."
    else
        log_err "Failed to install missing dependencies!"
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
echo $PASSWORD | sudo -S systemctl daemon-reload
log_info "Systemd daemon reloaded."

log_info "Updating .bashrc..."

cp "$HOME/.bashrc" "$HOME/.bashrc.bak"

sed -i -E '/^[[:space:]]*#*[[:space:]]*export[[:space:]]+RMW_IMPLEMENTATION=/d' "$HOME/.bashrc"
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> "$HOME/.bashrc"

sed -i -E '/^[[:space:]]*#*[[:space:]]*export[[:space:]]+CYCLONEDDS_URI=/d' "$HOME/.bashrc"
echo 'export CYCLONEDDS_URI=file:///$HOME/cyclone_dds.xml' >> "$HOME/.bashrc"

log_info "Updating ROS_DOMAIN_ID from DDS Domain Id..."

DDS_XML_FILE="$HOME/cyclone_dds.xml"
DDS_DOMAIN_ID="$(sed -nE 's/.*<Domain[[:space:]]+Id="([0-9]+)".*/\1/p' "$DDS_XML_FILE" | head -n 1)"

if [[ -z "$DDS_DOMAIN_ID" ]]; then
    log_err "Domain Id not found in $DDS_XML_FILE"
else
    # Use decimal conversion so 001, 01, and 00001 become 1.
    DDS_DOMAIN_ID_NUMBER=$((10#$DDS_DOMAIN_ID))

    touch "$HOME/.bashrc"
    sed -i -E '/^[[:space:]]*#*[[:space:]]*export[[:space:]]+ROS_DOMAIN_ID[[:space:]]*=/d' "$HOME/.bashrc"
    echo "export ROS_DOMAIN_ID=$DDS_DOMAIN_ID_NUMBER" >> "$HOME/.bashrc"

    log_info "Updated .bashrc: ROS_DOMAIN_ID=$DDS_DOMAIN_ID_NUMBER"
fi
