#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "February 27, 2025"
__update__    = "October 13, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Test communication with FTS actuators
'''

import time
from termcolor import cprint
from Setting.Macros.fts_macros import *
from Library.FTS_ACTUATOR import Manager as fts_actuator_manager


if __name__ == '__main__':
    chain = input("Test right hand (rh) or left hand (lh) chain? ")
    if chain == 'rh':
        fam = fts_actuator_manager.FTSActuatorManager(port=HAND_R_FTS_PORT, baudrate=FTS_BAUDRATE)
        fts_list = HAND_R_FTS_ID_LIST
    elif chain == 'lh':
        fam = fts_actuator_manager.FTSActuatorManager(port=HAND_L_FTS_PORT, baudrate=FTS_BAUDRATE)
        fts_list = HAND_L_FTS_ID_LIST
    else:
        cprint("ERROR INPUT!", 'red')
        exit()

    # return delay time
    # error = fam.write(fts_list, [FTS_REGISTER_RETURN_DELAY_TIME], [[FTS[FTS_RETURN_DELAY_TIME][FTS]] for FTS in fts_list])
    # print(error)

    # present current, velocity, position
    gsr_present_current_velocity_position = fam.sync_read_setup(fts_list,[FTS_REGISTER_PRESENT_CURRENT,FTS_REGISTER_PRESENT_SPEED,FTS_REGISTER_PRESENT_POSITION],)

    while True:
        loop_start_time = time.time()
        data = fam.sync_read(gsr_present_current_velocity_position)
        # data, error = fam.read(fts_list, [FTS_REGISTER_PRESENT_VELOCITY, FTS_REGISTER_PRESENT_POSITION])
        print(data)
        # time.sleep(0.2)
        print(1. / (time.time() - loop_start_time))