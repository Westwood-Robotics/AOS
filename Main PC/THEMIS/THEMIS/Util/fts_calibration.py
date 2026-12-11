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
Script for homing calibration of HD-1910-C001 FTS actuators.
'''


import time
import argparse
import traceback
import numpy as np
from Setting.Macros.fts_macros import *
import Library.FTS_ACTUATOR.FTS_Actuation as ACT
from Library.FTS_ACTUATOR import Manager as fts_actuator_manager


def home_fts(fam, fts_id):
    
    if fam.write([fts_id], [FTS_REGISTER_TORQUE_ENABLE], [[0]])[0] != 0:
        return False

    chain = +3 if fts_id <= 7 else -3
    _, motor_zeros = ACT.motor_joint_map(0, chain, np.array([0., 1.]), np.zeros(7), np.zeros(7))
    desired = round(motor_zeros[(fts_id - 1) % 7])
    result, error = fam.calibrate_position(fts_id, desired)
    if result != 0 or error != 0:
        return False

    time.sleep(0.1)
    positions = []
    for _ in range(10):
        data, errors = fam.read([fts_id], [FTS_REGISTER_PRESENT_POSITION])
        if data[0][0] is None or errors[0] not in (0, None):
            return False
        positions.append(fam.decode_feedback(np.array([data[0][0]]))[0])
        time.sleep(0.01)

    present = round(sum(positions) / len(positions))
    position_error = (present - desired + 2048) % 4096 - 2048
    return abs(position_error) <= 2


if __name__ == "__main__":
    
    parser = argparse.ArgumentParser(description="FTS Homing Calibration")
    parser.add_argument("--id", type=int, required=True, help="FTS ID (1-14)")

    args    = parser.parse_args()
    succeed = False 
    fam     = None
    try:
        if 1 <= args.id <= 7:
            fam = fts_actuator_manager.FTSActuatorManager(HAND_R_FTS_PORT, FTS_BAUDRATE)
        elif 8 <= args.id <= 14:
            fam = fts_actuator_manager.FTSActuatorManager(HAND_L_FTS_PORT, FTS_BAUDRATE)
        else:
            raise ValueError("Invalid hand FTS ID: %d" % args.id)

        succeed = home_fts(fam, args.id)
    except Exception:
        traceback.print_exc()
    finally:
        if fam is not None:
            fam.close_port()
        print(succeed)


