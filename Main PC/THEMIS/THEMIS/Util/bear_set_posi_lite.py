#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 25, 2025"
__update__    = "October 11, 2025"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for setting absolute position of BEAR actuators lite version
'''

import time
import argparse
import traceback
from Setting.Macros.bear_macros import *
from Library.BEAR_ACTUATOR import Manager as bear_actuator_manager


def set_bear(bam, bear_id):
    global succeed

    if bear_id == BEAR_HIP_PITCH_R:
        desired_position = +75 * DEG2RAD
    elif bear_id == BEAR_HIP_PITCH_L:
        desired_position = -75 * DEG2RAD
    elif bear_id == BEAR_KNEE_R:
        desired_position = -0.4073 * DEG2RAD
    elif bear_id == BEAR_KNEE_L:
        desired_position = +0.4073 * DEG2RAD
    elif bear_id in [BEAR_ANKLE_IN_R, BEAR_ANKLE_OUT_L]:
        desired_position = -0.9846 + 0.07 * 1
    elif bear_id in [BEAR_ANKLE_IN_L, BEAR_ANKLE_OUT_R]:
        desired_position = +0.9846 - 0.07 * 1
    elif bear_id == BEAR_HEAD_PITCH:
        desired_position = +61 * DEG2RAD
    else:
        desired_position = 0

    # present_position = 0
    # sample_num = 10
    # for _ in range(sample_num):
    #     present_position += bam.get_present_position([bear_id])[0] / sample_num
    #     time.sleep(0.01)
    
    time.sleep(0.5)
    tolerance = 1.
    bam.set_posi([bear_id], [desired_position], [tolerance])
    time.sleep(0.5)
    ping_info = bam.ping([bear_id])
    if ping_info[0][1] >> 2 & 1:
        pass
        # print("Failed to set absolute position!!!")
    else:
        succeed = True
        # print("Setting absolute position succeeded.")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="BEAR Setting Absolute Position")
    parser.add_argument("--id", type=int, help="BEAR ID Number")

    args = parser.parse_args()

    succeed = False

    # print("====== THEMIS BEAR Setting Absolute Position Lite Version ======")
    try:
        if 1 <= args.id <= 6:
            bam = bear_actuator_manager.BearActuatorManager(port=LEG_R_BEAR_PORT, baudrate=BEAR_BAUDRATE)
        elif 7 <= args.id <= 12:
            bam = bear_actuator_manager.BearActuatorManager(port=LEG_L_BEAR_PORT, baudrate=BEAR_BAUDRATE)
        elif 13 <= args.id <= 19:
            bam = bear_actuator_manager.BearActuatorManager(port=ARM_R_BEAR_PORT, baudrate=BEAR_BAUDRATE)
        elif 20 <= args.id <= 26:
            bam = bear_actuator_manager.BearActuatorManager(port=ARM_L_BEAR_PORT, baudrate=BEAR_BAUDRATE)
        elif 27 <= args.id <= 28:
            bam = bear_actuator_manager.BearActuatorManager(port=HEAD_BEAR_PORT, baudrate=BEAR_BAUDRATE)
        else:
            # print("Error input!")
            exit()

        set_bear(bam, args.id)
    except:
        traceback.print_exc()
    finally:
        print(succeed)