#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.6"
__status__    = "Production"
COMMENT

source $HOME/THEMIS/THEMIS/Beta/settings.conf

if [[ "$1" == "-v" || "$1" == "-verbose" ]]; then
    HIDE_LOG=false
else
    HIDE_LOG=true
fi

echo '$$$$$$ ***** v0.2.4 START SYSTEM HEALTH CHECK ****** $$$$$$$'
echo ''

# --- Colors ---
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# --- Environment Setup ---
source ~/.bashrc
source /opt/ros/humble/setup.bash 2>/dev/null

sleep 3s

# --- ROS 2 topic  ---
robot_pose_topic="/robot_pose"
costmap_topic="/local_costmap/costmap"
zedxm_topic="/zedxm/zedxm/rgb/color/rect/image/compressed_custom"
zed2i_topic="/zed2i/zed2i/rgb/color/rect/image/compressed_custom"
threadState_topic="/thread_state"
detectedBox_topic="/detected_objects_with_size"

# --- ROS 2 node  ---
apf_node="/apf_teleop_node"
point_cut_node="/point_cloud_clipping_node"

# --- Screen Configuration ---
SESSION_NAME="themis"
EXPECTED_WINDOWS=("grasp" "memory_pub" "themis_handle" "urdf_pub" "ui" "gamepad" "bear_right_leg" "bear_left_leg" "bear_right_arm" "bear_left_arm" "bear_head" "dxl_right_hand" "dxl_left_hand" "sense" "estimation" "control" "locomotion" "manipulation" "command" "data" "posture" "battery" "auxiliary")

# --- Credentials from ips.sh
HEAD_USER_HOST="nvidia@${HEAD_IP}"
HEAD_PASS="nvidia"
BODY_USER_HOST="nvidia@${BODY_IP}"
BODY_PASS="nvidia"

# ==========================================
#                   HELPERS
# ==========================================

check_latency() {
    local ip=$1
    local output=$(ping -c 1 -W 1 "$ip" 2>/dev/null | grep 'time=' | awk -F'time=' '{print $2}' | awk '{print $1}')
    if [ -z "$output" ]; then echo -ne "${RED}TIMEOUT IN 1 SECOND${NC}"; else echo -ne "${GREEN}${output}ms${NC}"; fi
}

check_local_state() {
    local line=$(systemctl list-units "$1" --type=service --state=active --no-legend --full 2>/dev/null)
    [ -z "$line" ] && echo "failed/inactive" || echo "$line" | awk '{print $4}'
}

check_remote_state() {
    local line=$(sshpass -p "$3" ssh -n -o ConnectTimeout=3 -o StrictHostKeyChecking=no "$1" "systemctl list-units $2 --type=service --state=active --no-legend --full" 2>/dev/null)
    [ $? -ne 0 ] || [ -z "$line" ] && echo "failed/inactive" || echo "$line" | awk '{print $4}'
}

show_local_logs() {
    echo -e "${CYAN}>>> Last 6 logs for $1:${NC}"
    journalctl -u "$1" -n 6 --no-pager 2>/dev/null | sed 's/^/  /'
}

show_remote_logs() {
    echo -e "${CYAN}>>> Last 6 logs for $2 on $1:${NC}"
    sshpass -p "$3" ssh -n -o ConnectTimeout=3 -o StrictHostKeyChecking=no "$1" "journalctl -u $2 -n 6 --no-pager" 2>/dev/null | sed 's/^/  /'
}

output_from_topic_and_service(){
    local topic_data=$1
    local service_name=$2
    local topic_name=$3
    local service_state=$4

    if [ -n "$topic_data" ]; then
        echo -e "${GREEN}✅ $2: $service_state${NC}"
        return 0;
    else
        echo -e "${YELLOW}⚠️ $2: $service_state, but topic $topic_name timeout!${NC}"
        return 1;
    fi
}

# ==========================================
#       EXECUTION STARTS HERE
# ==========================================

echo ""
echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}       SYSTEM NETWORK LATENCY             ${NC}"
echo -e "${CYAN}==========================================${NC}"
echo -ne "NUC  ($NUC_IP): "; check_latency "$NUC_IP"; echo ""
echo -ne "HEAD ($HEAD_IP): "; check_latency "$HEAD_IP"; echo ""
echo -ne "BODY ($BODY_IP): "; check_latency "$BODY_IP"; echo ""
echo ""


echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}       ROS DOMAIN ID CHECK                ${NC}"
echo -e "${CYAN}==========================================${NC}"

# Get ROS_DOMAIN_ID from each machine
NUC_DOMAIN=$(grep 'ROS_DOMAIN_ID' ~/.bashrc | tail -1 | grep -oP '(?<==)\d+')
HEAD_DOMAIN=$(sshpass -p "$HEAD_PASS" ssh -n -o ConnectTimeout=3 -o StrictHostKeyChecking=no "$HEAD_USER_HOST" "grep 'ROS_DOMAIN_ID' ~/.bashrc | tail -1 | grep -oP '(?<==)\d+'" 2>/dev/null)
BODY_DOMAIN=$(sshpass -p "$BODY_PASS" ssh -n -o ConnectTimeout=3 -o StrictHostKeyChecking=no "$BODY_USER_HOST" "grep 'ROS_DOMAIN_ID' ~/.bashrc | tail -1 | grep -oP '(?<==)\d+'" 2>/dev/null)

echo -e "NUC  ROS_DOMAIN_ID: ${CYAN}${NUC_DOMAIN:-NOT FOUND}${NC}"
echo -e "HEAD ROS_DOMAIN_ID: ${CYAN}${HEAD_DOMAIN:-NOT FOUND}${NC}"
echo -e "BODY ROS_DOMAIN_ID: ${CYAN}${BODY_DOMAIN:-NOT FOUND}${NC}"

#if NUC_DOMAIN is "001", this will convert it to 1, so that the comparison can be done correctly
[ -n "$NUC_DOMAIN" ] && NUC_DOMAIN=$((10#$NUC_DOMAIN))
[ -n "$HEAD_DOMAIN" ] && HEAD_DOMAIN=$((10#$HEAD_DOMAIN))
[ -n "$BODY_DOMAIN" ] && BODY_DOMAIN=$((10#$BODY_DOMAIN))

# Consistency check
if [ -n "$NUC_DOMAIN" ] && [ "$NUC_DOMAIN" -eq "$HEAD_DOMAIN" ] 2>/dev/null && [ "$HEAD_DOMAIN" -eq "$BODY_DOMAIN" ] 2>/dev/null; then
    echo -e "${GREEN}✅ ROS_DOMAIN_ID is consistent across all machines${NC}"
else
    echo -e "${RED}❌ ROS_DOMAIN_ID mismatch! Please check .bashrc on each machine${NC}"
    echo -e "${RED}   NUC  : ${NUC_DOMAIN:-NOT FOUND}${NC}"
    echo -e "${RED}   HEAD : ${HEAD_DOMAIN:-NOT FOUND}${NC}"
    echo -e "${RED}   BODY : ${BODY_DOMAIN:-NOT FOUND}${NC}"
    echo -e "${YELLOW}⚠️  Health check aborted due to domain ID mismatch!${NC}"
    exit 1
fi
echo ""



echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}       CHECK ALL AVIABLE SCREENS          ${NC}"
echo -e "${CYAN}==========================================${NC}"
echo ""

# --- 1. Startup Service & Screen (Local on NUC) ---
STATE=$(check_local_state "startup.service")
if [ "$STATE" = "failed/inactive" ]; then
   echo -e "${RED}❌ Startup service not running: $STATE${NC}"
else
   echo -e "${GREEN}✅ startup.service state: $STATE${NC}"

   if ! screen -list | grep -q "\.${SESSION_NAME}"; then
         echo -e "${RED}Error: Screen session '$SESSION_NAME' not found.${NC}"
   else
         windows_list=$(screen -S "$SESSION_NAME" -Q windows)
         for win in "${EXPECTED_WINDOWS[@]}"; do
            count=$(echo "$windows_list" | grep -o -w "$win" | wc -l)
            if [ "$count" -eq 0 ]; then
                echo -e "[ ${RED}MISSING${NC} ] Screen '$win' not found!"
            elif [ "$count" -eq 1 ]; then
                echo -e "[ ${GREEN}OK${NC} ] Screen '$win' exists."
            else
                echo -e "[ ${YELLOW}DUPLICATE${NC} ] Screen '$win' found ${count} times!"
            fi
         done
   fi
fi

echo ""
echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}       SYSTEM SERVICE HEALTH CHECK        ${NC}"
echo -e "${CYAN}==========================================${NC}"
echo ""

# --- 1.1 Memory Publisher (Local Topic) ---
TOPIC_DATA=$(timeout 5 ros2 topic echo $threadState_topic --once 2>/dev/null)
if [ -n "$TOPIC_DATA" ]; then
    echo -e "${GREEN}✅ Memory pub is online.${NC}"
else
    echo -e "${RED}❌ Memory pub offline: No data from $threadState_topic.${NC}"
fi

# --- 2. Aggregator API (Local) ---
STATE=$(check_local_state "aggregator_api.service")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ aggregator_api.service failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_local_logs "aggregator_api.service"
    fi
else
    echo -e "${GREEN}✅ aggregator_api.service: $STATE${NC}"
fi


# --- 3. SLAM Localization (Remote Body + Local Topic) ---
STATE=$(check_remote_state "$BODY_USER_HOST" "slam_localization.service" "$BODY_PASS")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ slam_localization.service failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_remote_logs "$BODY_USER_HOST" "slam_localization.service" "$BODY_PASS"
    fi
else
    TOPIC_DATA=$(timeout 5 ros2 topic echo $robot_pose_topic --once 2>/dev/null)
    if ! output_from_topic_and_service "$TOPIC_DATA" "slam_localization.service" "$robot_pose_topic" "$STATE" && [ "$HIDE_LOG" = false ]; then
        show_remote_logs "$BODY_USER_HOST" "slam_localization.service" "$BODY_PASS"
    fi
fi


# --- 4. Auto Navigation (Remote Head + Local Topic) ---
STATE=$(check_remote_state "$HEAD_USER_HOST" "auto_navigation.service" "$HEAD_PASS")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ auto_navigation failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_remote_logs "$HEAD_USER_HOST" "auto_navigation.service" "$HEAD_PASS"
    fi
else
    TOPIC_DATA=$(timeout 5 ros2 topic echo $costmap_topic --once 2>/dev/null)
    if ! output_from_topic_and_service "$TOPIC_DATA" "auto_navigation.service" "$costmap_topic" "$STATE" && [ "$HIDE_LOG" = false ]; then
        show_remote_logs "$HEAD_USER_HOST" "auto_navigation.service" "$HEAD_PASS"
    fi
 fi

# --- 5. APF State (Remote He ad + Local Node Info) ---
STATE=$(check_remote_state "$HEAD_USER_HOST" "apf.service" "$HEAD_PASS")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ apf.service failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_remote_logs "$HEAD_USER_HOST" "apf.service" "$HEAD_PASS"
    fi
elif ! ros2 node info $apf_node > /dev/null 2>&1; then
   echo -e "${YELLOW}⚠️ apf.service: $STATE, but ROS2 node [$apf_node] not found!${NC}"
else
    echo -e "${GREEN}✅ apf.service: $STATE${NC}"
fi

# --- 6. ZED2i Camera (Remote Head + Local Topic) ---
STATE=$(check_remote_state "$HEAD_USER_HOST" "zed_camera.service" "$HEAD_PASS")
if [ "$STATE" = "failed/inactive" ]; then
   echo -e "${RED}❌ ZED2i failed!${NC}"
   if [ "$HIDE_LOG" = false ]; then
      show_remote_logs "$HEAD_USER_HOST" "zed_camera.service" "$HEAD_PASS"
   fi
else
    TOPIC_DATA=$(timeout 5 ros2 topic echo $zed2i_topic --once 2>/dev/null)
    if ! output_from_topic_and_service "$TOPIC_DATA" "zed_camera.service" "$zed2i_topic" "$STATE" && [ "$HIDE_LOG" = false ]; then
        show_remote_logs "$HEAD_USER_HOST" "zed_camera.service" "$HEAD_PASS"
    fi
fi

# --- 7. ZEDxm Camera (Remote Body + Local Topic) ---
STATE=$(check_remote_state "$BODY_USER_HOST" "zedxm_camera.service" "$BODY_PASS")
if [ "$STATE" = "failed/inactive" ]; then
   echo -e "${RED}❌ ZEDXM failed!${NC}"
   if [ "$HIDE_LOG" = false ]; then
      show_remote_logs "$BODY_USER_HOST" "zedxm_camera.service" "$BODY_PASS"
   fi
else
    TOPIC_DATA=$(timeout 5 ros2 topic echo $zedxm_topic --once 2>/dev/null)
    if ! output_from_topic_and_service "$TOPIC_DATA" "zedxm_camera.service" "$zedxm_topic" "$STATE" && [ "$HIDE_LOG" = false ]; then
        show_remote_logs "$BODY_USER_HOST" "zedxm_camera.service" "$BODY_PASS"
    fi
fi

# --- 8. Object Detection (Remote Head + Local Topic) ---
STATE=$(check_remote_state "$HEAD_USER_HOST" "run-object-detection.service" "$HEAD_PASS")
if [ "$STATE" = "failed/inactive" ]; then
   echo -e "${RED}❌ Object detection failed!${NC}"
   if [ "$HIDE_LOG" = false ]; then
      show_remote_logs "$HEAD_USER_HOST" "run-object-detection.service" "$HEAD_PASS"
   fi
else
    TOPIC_DATA=$(timeout 5 ros2 topic echo $detectedBox_topic --once 2>/dev/null)
    if ! output_from_topic_and_service "$TOPIC_DATA" "run-object-detection.service" "$detectedBox_topic" "$STATE" && [ "$HIDE_LOG" = false ]; then
        show_remote_logs "$HEAD_USER_HOST" "run-object-detection.service" "$HEAD_PASS"
    fi
fi

# --- 9. Click-to-Map (Remote Head) ---
STATE=$(check_remote_state "$HEAD_USER_HOST" "start_click_to_map.service" "$HEAD_PASS")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ click_to_map failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_remote_logs "$HEAD_USER_HOST" "start_click_to_map.service" "$HEAD_PASS"
    fi
else
    echo -e "${GREEN}✅ start_click_to_map.service: $STATE${NC}"
fi

# --- 10. Point Cut (Remote Body + Local Node Info) ---
STATE=$(check_remote_state "$BODY_USER_HOST" "point_cut.service" "$BODY_PASS")
if [ "$STATE" = "failed/inactive" ]; then
    echo -e "${RED}❌ point_cut.service failed!${NC}"
    if [ "$HIDE_LOG" = false ]; then
       show_remote_logs "$BODY_USER_HOST" "point_cut.service" "$BODY_PASS"
    fi
elif ! ros2 node info $point_cut_node > /dev/null 2>&1; then
   echo -e "${YELLOW}⚠️ point_cut: $STATE, but node [$point_cut_node] not found!${NC}"
else
    echo -e "${GREEN}✅ point_cut.service: $STATE${NC}"
fi

# --- 11. Check TF transform ---
LOGS=$(timeout 3s ros2 run tf2_ros tf2_echo map zed2i_left_camera_optical_frame 2>&1)

 echo "$LOGS"

 if echo -e "$LOGS" | grep -q "At time"; then
    echo -e "${GREEN}✅ TF transform detected${NC}"
else
    echo -e "${RED}❌ TF transform not detected${NC}"
fi

echo -e "\n${YELLOW}--- Health Check Finished ---${NC}"
