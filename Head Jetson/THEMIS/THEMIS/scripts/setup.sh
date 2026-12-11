#!/bin/bash
<< 'COMMENT'
__author__    = "WestwoodRobotics"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 18, 2025"
__update__    = "Sep 21, 2026"
__project__   = "THEMIS"
__version__   = "0.4.0"
__status__    = "Product"
COMMENT

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

log_info() { echo -e "${GREEN}[INFO] $(date +'%Y-%m-%d %H:%M:%S') - $1${NC}"; }
log_warn() { echo -e "${YELLOW}[WARN] $1${NC}"; }
log_err() { echo -e "${RED}[ERROR] $1${NC}"; }

echo "===================================================="
log_info "Starting AOS Updater vICRA-2026"
log_info "Project: AOS | Update Date: Jun 01, 2026"
echo "===================================================="


find $HOME/THEMIS/THEMIS/ -type f -name "*.sh" -exec chmod +x {} +

cd $HOME/THEMIS/THEMIS/packages
pip install numpy-1.26.4-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl
cd
readonly PASSWORD=nvidia
# debian packages installation
log_info "Step 1: Installing new debian packages..."
if [ -d "$HOME/THEMIS/THEMIS/packages/" ]; then
    cd $HOME/THEMIS/THEMIS/packages/
    readonly PASSWORD=nvidia
    # check result
    if echo $PASSWORD | sudo -S dpkg -i *.deb; then
        log_info "Debian packages installed successfully."
    else
        log_err "Failed to install some debian packages!"
    fi
else
    log_warn "Directory ~/THEMIS/THEMIS/packages/ not found, skipping deb installation."
fi

# replace startup services
log_info "Step 2: Updating systemd startup services..."
cd $HOME/THEMIS/THEMIS/startup_service/ || { log_err "Cannot enter ~/THEMIS/THEMIS/startup_service/"; exit 1; }
readonly PASSWORD=nvidia
# print services name
log_info "Copying: $(ls *.service | xargs)"

#disable old services
echo $PASSWORD | sudo -S systemctl disable zed_camera.service
echo $PASSWORD | sudo -S systemctl disable auto_navigation.service

echo $PASSWORD | sudo -S cp *.service /etc/systemd/system/

#enable new services
echo $PASSWORD | sudo -S systemctl enable startup.service
#restart services
echo $PASSWORD | sudo -S systemctl daemon-reload

log_info "Systemd daemon reloaded."

log_info "Step 3: Setting script permissions..."
cd $HOME/THEMIS/THEMIS/ros2_detection/src || log_warn "ros2_detection directory not found."
#chmod +x run_object_detection.sh start_click_to_map.sh
log_info "Detection scripts are now executable."

# build wrapper
log_info "Step 4: Starting ROS 2 workspace build (Colcon),this may takes a bit of time, please be patient..."
WS_DIR="$HOME/THEMIS/THEMIS/ros2_ws"
if [ -d "$WS_DIR" ]; then
    cd "$WS_DIR" || { log_err "ros2_ws not found!"; exit 1; }
    rm -rf build/ install/ log/

    [ -f "/opt/ros/humble/setup.bash" ] && source /opt/ros/humble/setup.bash

    if colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release --parallel-workers $(nproc); then
        log_info "Colcon build successful."

        log_info "Updating .bashrc..."

        cp "$HOME/.bashrc" "$HOME/.bashrc.bak"

        sed -i "/ros2_ws\/install\/setup.bash/d" "$HOME/.bashrc"

        NEW_SOURCE="source $HOME/THEMIS/THEMIS/ros2_ws/install/setup.bash"
        echo "$NEW_SOURCE" >> "$HOME/.bashrc"

        log_info "Updating DDS environment in .bashrc..."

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

        echo "----------------------------------------------------"
        log_info "SUCCESS: All components updated."
        log_warn "Please run 'source ~/.bashrc' or restart terminal to apply changes."
    else
        log_err "Colcon build failed!"
        exit 1
    fi
else
    log_err "$WS_DIR not found!"
fi
