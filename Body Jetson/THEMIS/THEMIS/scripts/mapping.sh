#!/bin/bash
<< 'COMMENT'
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "Sep 20, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"
COMMENT

export DISPLAY=:0

MY_PID=$$
echo "[SYSTEM] SCRIPT_PID: $MY_PID"

MAX_RETRIES=3
SAVE_SUCCESS=1

HEAD_ADDRESS="nvidia@192.168.0.12"
NUC_ADDRESS="themis@192.168.0.11"

HEAD_PASS="nvidia"
NUC_PASS="themis"

# ============================================

report_status() {
   local step_name=$1
   local status=$2
   local message=$3
   echo "[STATUS] {\"step\": \"$step_name\", \"result\": $status, \"msg\": \"$message\"}"
}


do_clean_threads(){
   pkill screen
   screen -dmS mapping
   cd /home/nvidia/THEMIS/THEMIS || { report_status "INIT" 1 "Folder not found"; exit 1; }
   screen -S mapping -X screen -t start_mapping
   screen -S mapping -X screen -t save_map
   screen -S mapping -X screen -t zed

   report_status "THREADS_CLEANED" 0 "Threads cleaned"
}

do_clean_database(){
   echo "[INFO] Stopping services and moving data..."

   local res_mv1=0
   if [[ -f "/home/nvidia/rtabmap.db" ]]; then
      mv /home/nvidia/rtabmap.db /home/nvidia/data/
      res_mv1=$?
   else
      echo "[INFO] rtabmap.db not found, skipping."
   fi

   local res_mv2=0
   for f in "/home/nvidia/map.pgm" "/home/nvidia/map.yaml"; do
      if [[ -f "$f" ]]; then
         mv "$f" /home/nvidia/map/
         res_mv2=$((res_mv2 + $?))
      else
         echo "[INFO] $f not found, skipping."
      fi
   done

   if [ $res_mv1 -eq 0 ] && [ $res_mv2 -eq 0 ]; then
      report_status "CLEAN_DATABASE" 0 "Process finished (missing files skipped)"
   else
      report_status "CLEAN_DATABASE" 1 "Failed: Move($res_mv1,$res_mv2)"
   fi
}


#4 start mapping
do_start_mapping(){
   #restart head startup.service
   sshpass -p "$HEAD_PASS" ssh -o StrictHostKeyChecking=no "$HEAD_ADDRESS" "echo $HEAD_PASS | sudo -S systemctl restart startup.service"
   sleep 5s

   #restart odom screen in NUC
   sshpass -p "$NUC_PASS" ssh -o StrictHostKeyChecking=no "$NUC_ADDRESS" "screen -S themis -p navigation_manager -X stuff '^C'; sleep 1; screen -S themis -p navigation_manager -X stuff 'source /home/themis/.bashrc && python3 -m Play.Navigation.navigation_manager^M'"
   sleep 5s

   screen -S mapping -p zed -X stuff 'source /home/nvidia/.bashrc && ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxm camera_name:=zedxm namespace:=zedxm\n'
   sleep 15s 
   screen -S mapping -p start_mapping -X stuff 'source /home/nvidia/.bashrc && ros2 launch rtabmap_examples zed.launch.py\n'
   sleep 10s
    if pgrep -f "rtabmap" > /dev/null; then
        report_status "START_MAPPING" 0 "ZEDXM restarted and RTAB-Map launched"
    else
        report_status "START_MAPPING" 1 "Failed to launch RTAB-Map"
    fi
}


do_save_map(){
   for ((i=1; i<=MAX_RETRIES; i++)); do
      echo "[INFO] Attempting to save map (Attempt $i/$MAX_RETRIES)..."

      screen -S mapping -p save_map -X stuff '^C'
      sleep 1s

      screen -S mapping -p save_map -X stuff 'source /home/nvidia/.bashrc && ros2 run nav2_map_server map_saver_cli -t /rtab_map -f map --occ 0.9 --free 0.1\n'

      sleep 5s

      if [ -f "/home/nvidia/map.yaml" ] && [ -f "/home/nvidia/map.pgm" ]; then
         SAVE_SUCCESS=0
         break
      fi
      echo "[WARN] Save attempt $i failed, retrying..."
   done

   if [ $SAVE_SUCCESS -eq 0 ]; then
      report_status "SAVE_MAP" 0 "Map files generated successfully" "UPDATE_MAP"
   else
      report_status "SAVE_MAP" 1 "Map files NOT found after $MAX_RETRIES attempts" "UPDATE_MAP"
   fi
}

do_stop_mapping_node(){
   screen -S mapping -p start_mapping -X stuff '^C'
   report_status "STOP_MAPPING_NODE" 0 "Mapping node stopped"
}


do_sync_map(){

   echo 'nvidia' | sudo -S cp /home/nvidia/map.yaml /home/nvidia/map.pgm /opt/ros/humble/share/navigation/map
   res1=$?

   DATE_DIR="Map_$(date +%Y-%m-%d-%H%M)"
   TARGET_PATH="/home/themis/THEMIS/THEMIS/Beta/assets/PGM/$DATE_DIR"


   sshpass -p "$NUC_PASS" ssh -o StrictHostKeyChecking=no "$NUC_ADDRESS" "/usr/bin/mkdir -p $TARGET_PATH"
   res_mkdir_nuc=$?

   if [ $res_mkdir_nuc -eq 0 ]; then
      sshpass -p "$NUC_PASS" scp -o StrictHostKeyChecking=no /home/nvidia/map.yaml /home/nvidia/map.pgm "$NUC_ADDRESS":"$TARGET_PATH/"
      res2=$?
   else
      res2=$res_mkdir_nuc
   fi

   if [ $res1 -eq 0 ] && [ $res2 -eq 0 ]; then
      report_status "SYNC_MAP" 0 "Maps synced to $NUC_ADDRESS and $HEAD_ADDRESS"
   else
      report_status "SYNC_MAP" 1 "Sync failed: HEAD_res=$res1, NUC_res=$res2"
   fi
}


do_restart_localization(){
   echo nvidia | sudo -S systemctl restart startup.service
   report_status "RESTART_STARTUP" $? "Startup service restarted"
}


case "$1" in
   "clean_threads")  do_clean_threads ;;
   "clean_db")       do_clean_database ;;
   "start_map")      do_start_mapping ;;
   "save_map")       do_save_map ;;
   "stop_node")      do_stop_mapping_node ;;
   "sync_map")       do_sync_map ;;
   "restart_loc")    do_restart_localization ;;
   *) echo "Unknown command: $1"; exit 1 ;;
esac
