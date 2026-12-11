#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "June 30, 2025"
__update__    = "September 24, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Locomotion Manager
'''

# import time
import traceback
# import scipy.linalg
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Play.Locomotion.THEMIS_locomotion as LCM
# import Library.MATH_FUNCTION.math_function as MF
from termcolor import cprint
# from Setting.Macros.constant_macros import *
from Play.Locomotion.locomotion_macros import *


def main_loop():
    # Control Frequency
    loop_frequency = 1000  # generate trajectory at 1000 Hz
    loop_duration  = 1. / loop_frequency
    loop_duration2 = loop_duration * 1.5

    update_command_frequency = 1
    update_command_duration = 1. / update_command_frequency

    check_thread_frequency = 10
    check_thread_duration  = 1. / check_thread_frequency

    # THEMIS Setup
    Themis = RDS.RobotDataManager(simulation=SIMULATION)

    # Locomotion Plan Setup
    lm = LCM.LocomotionManager(robot=Themis, frequency=loop_frequency)

    print("====== THEMIS Locomotion Manager Thread is running at", loop_frequency, "Hz... ======")

    last_update_command_time = Themis.get_system_time() - 329.329
    last_check_thread_time = Themis.get_system_time()

    thread_check = False
    
    t0 = Themis.get_system_time()
    while True:
        # time info
        loop_start_time = Themis.get_system_time()

        # check threading issue
        last_check_thread_elapse = loop_start_time - last_check_thread_time
        if last_check_thread_elapse > check_thread_duration:
            last_check_thread_time = loop_start_time
            if Themis.thread_issue(thread_name='locomotion_manager'):
                Themis.stop_threading()

        if not thread_check and loop_start_time - t0 > 1.:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({'locomotion_manager': np.array([1])}, opt='update')  # thread is running
            thread_check = True

        # update command
        last_update_command_elapse = loop_start_time - last_update_command_time
        if last_update_command_elapse > update_command_duration:
            last_update_command_time = loop_start_time
            Themis.update_locomotion_commands()
            
            lm.update_locomotion_command(touchdown_compensation=Themis.touchdown_compensation)
            
        # run locomotion manager
        lm.update()

        # check time to ensure the thread stays at a consistent running loop
        loop_elapsed_time = Themis.get_system_time() - loop_start_time
        if loop_elapsed_time > loop_duration2:
            cprint("Delayed %.2f ms" % (1e3 * (loop_elapsed_time - loop_duration)), 'yellow')
        elif loop_elapsed_time < loop_duration:
            # if HARDWARE:
            #     time.sleep(max(0, loop_duration - loop_elapsed_time - 5e-5))
            # else:
            #     while Themis.get_system_time() - loop_start_time < loop_duration:
            #         time.sleep(0.00005)
            
            Themis.delay_time(loop_duration - loop_elapsed_time)


if __name__ == '__main__':
    # main_loop()
    try:
        main_loop()
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({'locomotion_manager': np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'locomotion_manager': np.array([2])}, opt='update')  # thread in error
