#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "Februay 25, 2026"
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

#cd $HOME/THEMIS/THEMIS/scripts/
#chmod +x *.sh

#ros2_detection installation
#cd $HOME/THEMIS/THEMIS/ros2_detection/src
#chmod +x run_object_detection.sh
#chmod +x start_click_to_map.sh
#chmod +x restart_detection.sh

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
echo $PASSWORD | sudo -S cp *.service /etc/systemd/system/
echo $PASSWORD | sudo -S systemctl enable zedxm_camera.service
echo $PASSWORD | sudo -S systemctl daemon-reload 
log_info "Systemd daemon reloaded."

log_info "Step 3: Setting script permissions..."
cd $HOME/THEMIS/THEMIS/ros2_detection/src || log_warn "ros2_detection directory not found."
chmod +x run_object_detection.sh start_click_to_map.sh
log_info "Detection scripts are now executable."

# build wrapper
log_info "Step 4: Starting ROS 2 workspace build (Colcon),this may takes a bit of time, please be patient..."
WS_DIR="$HOME/THEMIS/THEMIS/ros2_ws"
if [ -d "$WS_DIR" ]; then
    cd "$WS_DIR" || { log_err "ros2_ws not found!"; exit 1; }
    
    [ -f "/opt/ros/humble/setup.bash" ] && source /opt/ros/humble/setup.bash

    if colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release --parallel-workers $(nproc); then
        log_info "Colcon build successful."
        
        log_info "Updating .bashrc..."

        cp "$HOME/.bashrc" "$HOME/.bashrc.bak"

        sed -i "/ros2_ws\/install\/setup.bash/d" "$HOME/.bashrc"

        NEW_SOURCE="source $HOME/THEMIS/THEMIS/ros2_ws/install/setup.bash"
        echo "$NEW_SOURCE" >> "$HOME/.bashrc"
        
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

