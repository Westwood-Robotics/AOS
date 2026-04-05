# Navigation Stack

## Table of Contents
1. [Overview](#overview)
2. [Prerequisites](#prerequisites)
3. [Updating](#updating)
4. [Package Descriptions](#package-descriptions)
5. [Scripts](#scripts)
6. [Troubleshooting](#troubleshooting)
---

## Overview
This module contains all packages and scripts related to **robot navigation**.  
All packages are precompiled `.deb` files already installed on the system.  
Each package and script in this module serves the navigation functionality.  
---

## Prerequisites
- **Operating System:** Ubuntu 22.04 LTS
- **Dependencies:** ROS 2, Nav2, Python 3.x, and required libraries    
---

## Updating
Precompiled `.deb` packages are already installed on the system.  
To verify installed packages:
```bash
dpkg -l | grep <package_name>
```

If a new `.deb` release of any navigation package is available, you can install it using the following command:

```bash
sudo dpkg -i <package_name>.deb
```

## Package Descriptions

### th02_a7_description
**Description:**  
URDF and kenematics publish node 
**Purpose:**
Subscribe joints poses and publish TF for robot kinematics

### themis_state_msg
**Description:**  
A custom messages-package

### themis_navigation
**Description:**  
Link between navigation stack and locomotion module

### shared_memory_publisher
**Description:**  
Publishes shared memory states to ros_api server

## Scripts
All shell (.sh) scripts are designed to launch their corresponding node programs. Each script contains the specific commands used to start the nodes, making it easy to see exactly how the programs are executed and to run them manually if needed.

## Troubleshooting
To check each thread running normally, using:
```bash
screen -r -p <screen name>
```
the screen names can be checked in script [startup.sh](startup_setup.sh)