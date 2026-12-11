#!/usr/bin/env python3
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 17, 2026"
__update__    = "September 18, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for homing calibration of DXL (XL330-M288-T) actuators
'''

import time
import argparse
import traceback
import numpy as np
from Setting.Macros.dxl_macros import *
from Library.ROBOT_MODEL import THEMIS_kinematics as KIN
from Library.DXL_ACTUATOR import Manager as dxl_actuator_manager

def home_dxl(dam, dxl_id):
    
    chain = +3 if dxl_id <= 7 else -3
    if dam.write([dxl_id], [DXL_REGISTER_TORQUE_ENABLE], [[0]])[0] != 0:
        return False
    
    motor_zeros = KIN.motor_joint_map(0, chain, np.array([0., 1.]), np.zeros(7), np.zeros(7))[1]
    desired     = round(motor_zeros[(dxl_id - 1) % 7])

    present, sample_num = 0, 10
    for _ in range(sample_num):
        data, error = dam.read([dxl_id], [DXL_REGISTER_PRESENT_POSITION])
        if data[0][0] is None or error[0] not in (0, None):
            return False
        value    = data[0][0]
        present += (value - 0x100000000 if value & 0x80000000 else value) / sample_num
        time.sleep(0.01)
    present = round(present)

    data, error = dam.read([dxl_id], [DXL_REGISTER_HOMING_OFFSET])
    if data[0][0] is None or error[0] not in (0, None):
        return False
    offset     = data[0][0]
    offset     = offset - 0x100000000 if offset & 0x80000000 else offset
    new_offset = offset + ((desired - present + 2048) % 4096) - 2048
    if abs(new_offset) > 1044479:
        return False

    # print("Desired position:", desired)
    # print("Present position:", present)
    # print("Present offset:  ", offset)
    # print("New offset:      ", new_offset)

    error = dam.write([dxl_id], [DXL_REGISTER_HOMING_OFFSET],[[new_offset & 0xFFFFFFFF]])
    if error[0] != 0:
        return False
    data, error = dam.read([dxl_id], [DXL_REGISTER_HOMING_OFFSET])
    reading     = data[0][0]
    if reading is None or error[0] not in (0, None):
        return False
    reading = reading - 0x100000000 if reading & 0x80000000 else reading
    return reading == new_offset


if __name__ == "__main__":
    
    parser = argparse.ArgumentParser(description="DXL Homing Calibration")
    parser.add_argument("--id", type=int, required=True, help="DXL ID (1-14)")
    
    args    = parser.parse_args()
    succeed = False 
    dam     = None
    try:
        if 1 <= args.id <= 7:
            dam = dxl_actuator_manager.DXLActuatorManager(HAND_R_DXL_PORT, DXL_BAUDRATE)
        elif 8 <= args.id <= 14:
            dam = dxl_actuator_manager.DXLActuatorManager(HAND_L_DXL_PORT, DXL_BAUDRATE)
        else:
            # raise ValueError("Invalid hand DXL ID: %d" % args.id)
            exit()

        succeed = home_dxl(dam, args.id)
    except Exception:
        traceback.print_exc()
    finally:
        if dam is not None:
            dam.close_port()
        print(succeed)
