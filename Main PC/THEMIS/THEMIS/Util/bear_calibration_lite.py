#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "October 11, 2025"
__update__    = "October 11, 2025"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for homing calibration of BEAR actuators lite version
'''

import time
import argparse
import traceback
from Setting.Macros.bear_macros import *
from Library.BEAR_ACTUATOR import Manager as bear_actuator_manager


def home_bear(bam, bear_id):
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

    present_position = 0
    sample_num = 10
    for _ in range(sample_num):
        present_position += bam.get_present_position([bear_id])[0] / sample_num
        time.sleep(0.01)

    present_offset = bam.get_homing_offset([bear_id])[0]
    new_offset = desired_position + present_offset - present_position
    if new_offset > 2 ** 17:
        new_offset -= 2 ** 18
    if new_offset < -2 ** 17:
        new_offset += 2 ** 18

    time.sleep(0.5)
    bam.set_homing_offset([bear_id], [new_offset])
    time.sleep(0.5)
    offset_reading = bam.get_homing_offset([bear_id])[0]
    if abs(offset_reading - new_offset) > 0.01:
        pass
        # print("Failed to write homing offset!!!")
    else:
        bam.save_config([bear_id])
        succeed = True
        # print("Homing succeeded.")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="BEAR Homing Calibration")
    parser.add_argument("--id", type=int, help="BEAR ID Number")

    args = parser.parse_args()

    succeed = False

    # print("====== THEMIS BEAR Homing Calibration Lite Version ======")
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

        home_bear(bam, args.id)
    except:
        traceback.print_exc()
    finally:
        print(succeed)