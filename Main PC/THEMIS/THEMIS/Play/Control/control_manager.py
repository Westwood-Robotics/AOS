#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 23, 2023"
__update__    = "February 27, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Whole-Body Control Manager
'''

import traceback
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Play.Control.THEMIS_control as CON
from termcolor import cprint
from Play.Control.control_macros import *
from Setting.Macros.constant_macros import *


def main_loop():
    # Control Frequency
    loop_frequency = 500  # run at 500 Hz
    loop_duration  = 1. / loop_frequency
    loop_duration2 = loop_duration * 1.5

    check_thread_frequency = 10
    check_thread_duration  = 1. / check_thread_frequency

    # Themis Setup
    Themis = RDS.RobotDataManager(simulation=SIMULATION)

    # Whole-Body Control Setup
    wbc = CON.WholeBodyControl(robot=Themis, frequency=loop_frequency)

    # Start Control
    if HARDWARE:
        confirm = input("Start whole-body control? (y/n) ")
        if confirm != 'y':
            exit()

    print("====== THEMIS Whole-Body Control Thread is running at", loop_frequency, "Hz... ======")

    last_check_thread_time = Themis.get_time()

    thread_check = False
    
    t0 = Themis.get_time()
    while True:
        # time info
        loop_start_time = Themis.get_time()

        # check threading issue
        last_check_thread_elapse = loop_start_time - last_check_thread_time
        if last_check_thread_elapse > check_thread_duration:
            last_check_thread_time = loop_start_time
            if Themis.thread_issue(thread_name='control'):
                Themis.stop_threading()
        
        # check safety issue
        if np.arccos(Themis.R_wb[2, 2]) > PI_3:
            raise RDS.ROBOT_FALLING

        if not thread_check and loop_start_time - t0 > 1.:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({'control': np.array([1])}, opt='update')  # thread is running
            thread_check = True

        # run whole-body control and update control commands
        # t0 = time.perf_counter()
        wbc.update()
        # t1 = time.perf_counter()
        # print('new', t1 - t0)
        # dt = t2 - t1
        # if dt > loop_duration:
        #     print(dt)

        # check time to ensure the thread stays at a consistent running loop
        loop_elapsed_time = Themis.get_time() - loop_start_time
        if loop_elapsed_time > loop_duration2:
            cprint("Delayed %.2f ms" % (1e3 * (loop_elapsed_time - loop_duration)), 'yellow')
        elif loop_elapsed_time < loop_duration:
            # if HARDWARE:
            #     time.sleep(max(0, loop_duration - loop_elapsed_time - 5e-5))
            # else:
            #     while Themis.get_time() - loop_start_time < loop_duration:
            #         time.sleep(0.00005)
            
            Themis.delay_time(loop_duration - loop_elapsed_time)


if __name__ == '__main__':
    # main_loop()
    try:
        main_loop()
    except RDS.ROBOT_FALLING:
        cprint("ROBOT FALLING! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'control': np.array([2])}, opt='update')  # robot falling
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({'control': np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'control': np.array([2])}, opt='update')  # thread in error