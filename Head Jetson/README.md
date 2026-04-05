# Head Jetson Documentation

## Table of Contents
1. [Overview](#overview)
2. [Prerequisites](#prerequisites)
3. [Updating](#updating)
4. [Package Descriptions](#package-descriptions)
5. [Scripts](#scripts)
6. [Troubleshooting](#troubleshooting)
---

## update ZED SDK
Before updating the software on head jetson, please update ZED SDK by running:
```bash
cd ~/THEMIS/THEMIS
chmod +x ZED_SDK_Tegra_L4T36.4_v5.1.2.zstd.run
./ZED_SDK_Tegra_L4T36.4_v5.1.2.zstd.run
```

## Overview
This module contains all packages and scripts related to **robot navigation** and **detection**.  
All packages are precompiled `.deb` files already installed on the system.  
Each package and script in this module serves the navigation and detection functionality.  
---

## Prerequisites
- **Operating System:** Ubuntu 22.04 LTS
- **Dependencies:** ROS 2, Nav2, Python 3.x, and required libraries    
---

## updating
you can simply copy all files in Head_Jetson/ to the home folder of head jetson,then update by running:
```bash
cd ~/THEMIS/THEMIS/scripts/
chmod +x setup.sh
./setup.sh
```

## Package Descriptions

### navigation
**Description:**  
Main navigation configs and parameters package 
**Purpose:**
Configs all the parameters and settings for different scens

### adjust_distance_with_obstacle_bt
**Description:**  
BT node for navigation distance fine tuning 
**Purpose:**
Adjust the robot's final position based on its current location relative to the target object and obstacles.

### themis_state_msg
**Description:**  
A custom messages-package

### apf_teleop
**Description:**  
The custom Artificial Potential Field (APF) controller modifies the user’s control inputs based on the perceived environment to avoid obstacles.

### compute_target_yaw_bt
**Description:**  
Adjust the robot's final orientation based on its current location relative to the target object

### final_goal_checker
**Description:**
A custom goal checker plugin

### semantic_costmap_layer
**Description:**
A custom costmap plugin

### object-detection
**Description:**
Responsible for publishing topics related to fixed-point navigation, object detection, object tracking, and attitude capture.

## Scripts
All shell (.sh) scripts are designed to launch their corresponding node programs. Each script contains the specific commands used to start the nodes, making it easy to see exactly how the programs are executed and to run them manually if needed.

## Troubleshooting
To check each service running normally, using:
```bash
journalctl -u <service_name> -f
```
To check each thread running normally, using:
```bash
screen -r -p <screen name>
```
To check if the target detection function on the Jetson device on the robot's head is working properly, useing:
```bash
screen -r detection -p <screen name>
```
the screen names can be checked in script [startup.sh](https://github.com/WR-Internal/AOS.dev/blob/0.2.4/Head%20Jetson/THEMIS/THEMIS/Action_with_Audio_LCM/Startup/startup_setup.sh)


