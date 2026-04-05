#!/bin/bash
<< COMMENT
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2025 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"
COMMENT

IPS=("192.168.0.13" "192.168.0.12")

REMOTE_PASS="nvidia"
LOCAL_PASS="themis"

echo "Starting shutdown enforcement..."

while true; do
  all_down=true

  for ip in "${IPS[@]}"; do
    if ping -c 1 -W 1 "$ip" &>/dev/null; then
      echo "$ip is still online. Sending shutdown command again..."

      sshpass -p "$REMOTE_PASS" ssh -tt \
        -o ConnectTimeout=3 \
        -o StrictHostKeyChecking=no \
        nvidia@$ip "echo $REMOTE_PASS | sudo -S shutdown -h now" \
        >/dev/null 2>&1 &

      all_down=false
    fi
  done

  # 等待本轮所有 ssh 发送完成
  wait

  if [ "$all_down" = true ]; then
    echo "All devices are offline."
    break
  fi

  sleep 2
done

echo "Shutting down local machine..."
echo "$LOCAL_PASS" | sudo -S shutdown -h now
