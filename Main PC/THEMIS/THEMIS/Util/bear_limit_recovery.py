#!/usr/bin/env python3
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "April 22, 2026"
__update__    = "September 18, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for BEAR actuators joint-limit recovery direction and angle calculation
'''

import time
import argparse
from Setting.Macros.bear_macros import *
from Library.BEAR_ACTUATOR import Manager as bear_actuator_manager


def calc_recovery(bam,bear_id,margin_deg=5.0):
    present_position = 0.0
    sample_num       = 10
    for _ in range(sample_num):
        present_position += bam.get_present_position([bear_id])[0] / sample_num
        time.sleep(0.01)

    q_min,q_max = bam.get_limit([bear_id],"position")[0]
    safe_min    = q_min + margin_deg * DEG2RAD
    safe_max    = q_max - margin_deg * DEG2RAD

    if present_position < safe_min:
        delta,status,direction = safe_min - present_position,"below_limit","positive"
    elif present_position > safe_max:
        delta,status,direction = safe_max - present_position,"above_limit","negative"
    else:
        delta,status,direction = 0.0,"safe","none"

    return {
        "success"         :True,
        "bear_id"         :bear_id,
        "status"          :status,
        "direction"       :direction,
        "move_deg"        :abs(delta * RAD2DEG),
        "signed_delta_deg":delta * RAD2DEG,
        "present_deg"     :present_position * RAD2DEG,
        "safe_min_deg"    :safe_min * RAD2DEG,
        "safe_max_deg"    :safe_max * RAD2DEG,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="BEAR Joint Limit Recovery")
    parser.add_argument("--id",type=int,required=True)
    parser.add_argument("--margin_deg",type=float,default=5.0)
    args = parser.parse_args()

    try:
        if 1 <= args.id <= 6:
            bam = bear_actuator_manager.BearActuatorManager(port=LEG_R_BEAR_PORT,baudrate=BEAR_BAUDRATE)
        elif 7 <= args.id <= 12:
            bam = bear_actuator_manager.BearActuatorManager(port=LEG_L_BEAR_PORT,baudrate=BEAR_BAUDRATE)
        elif 13 <= args.id <= 19:
            bam  = bear_actuator_manager.BearActuatorManager(port=ARM_R_BEAR_PORT,baudrate=BEAR_BAUDRATE)
        elif 20 <= args.id <= 26:
            bam = bear_actuator_manager.BearActuatorManager(port=ARM_L_BEAR_PORT,baudrate=BEAR_BAUDRATE)
        elif 27 <= args.id <= 28:
            bam = bear_actuator_manager.BearActuatorManager(port=HEAD_BEAR_PORT,baudrate=BEAR_BAUDRATE)
        else:
            # raise ValueError(f"Invalid BEAR ID: {args.id}")
            exit()
        result = calc_recovery(bam,args.id,args.margin_deg)
    except Exception as error:
        result = {
            "success":False,
            "bear_id":args.id,
            "error"  :str(error),
        }

    if result["success"]:
        print(f'1 {result["direction"]} {result["move_deg"]:.6f} {result["signed_delta_deg"]:.6f}')
    else:
        print("0 error 0.000000 0.000000")