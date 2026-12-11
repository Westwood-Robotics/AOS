#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "February 24, 2026"
__update__    = "September 16, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"


"""
Gripper manager.
"""

import traceback
import numpy as np
from termcolor import cprint
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Library.HAND_CONTROLLER.grasp as GC



def main_loop():
    Themis = RDS.RobotDataManager()
    
    check_thread_frequency = 10
    check_thread_duration  = 1.0 / check_thread_frequency
    last_check_thread_time = Themis.get_time()
    
    print("====== THEMIS gripper Thread is running at", check_thread_frequency, "Hz... ======")

    thread_check = False
    t0 = Themis.get_time()
    

    while True:
        loop_start_time = Themis.get_time()

        if loop_start_time - last_check_thread_time > check_thread_duration:
            last_check_thread_time = loop_start_time
            if Themis.thread_issue(thread_name="manipulation"):
                Themis.stop_threading()

        if not thread_check and loop_start_time - t0 > 1:
            cprint("THREAD IS DOING GREAT!", "green")
            MM.THREAD_STATE.set({"manipulation": np.array([1])}, opt="update")  # thread is running
            thread_check = True

        grasp.running()



if __name__ == "__main__":

    grasp = GC.GraspRunning()
    try:
        main_loop()
    except RDS.THREAD_STOP:
        grasp.stop_drop_monitor()
        cprint("THREAD STOPPED PEACEFULLY!", "light_grey")
        MM.THREAD_STATE.set({"manipulation": np.array([0])}, opt="update")  # thread is stopped
    except (Exception, KeyboardInterrupt):
        grasp.stop_drop_monitor()
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", "red")
        MM.THREAD_STATE.set({"manipulation": np.array([2])}, opt="update")  # thread in error
    finally:
        grasp.reset_shared_memory(start=True, zero=True, ready=True)
