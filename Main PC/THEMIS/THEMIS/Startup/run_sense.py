#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 10, 2023"
__update__    = "June 10, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for communication with IMU and pico
'''

import time
import traceback
import numpy as np
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Library.MATH_FUNCTION.math_function as MF
from termcolor import cprint
from Setting.Macros.constant_macros import *
from Library.THEMIS_SENSE.IMU import Manager as imu_sense_manager


def main_loop():
    Themis = RDS.RobotDataManager()

    # loop_freq     = 2000
    # loop_duration = 1. / loop_freq

    new_data_frequency       = 1000
    update_command_frequency = 1
    check_thread_frequency   = 10

    new_data_duration       = 1. / new_data_frequency
    new_data_duration2      = new_data_duration * 1.5
    update_command_duration = 1. / update_command_frequency
    check_thread_duration   = 1. / check_thread_frequency

    filtered_accel = np.array([0., 0., GRAVITY_ACCEL])
    filtered_omega = np.zeros(3)

    print("====== THEMIS Sense Communication Thread is running at", new_data_frequency, "Hz... ======")

    last_new_data_time       = time.perf_counter() - 329.
    last_update_command_time = time.perf_counter() - 329.329
    last_check_thread_time   = time.perf_counter()

    error_threshold = 100
    error_count = 0
    # error_step = error_threshold / new_data_frequency / 0.1  # error if no data in 0.1 seconds
    error_step = 1
    thread_check = False

    t0 = time.perf_counter()
    while True:
        loop_start_time = time.perf_counter()

        # check threading issue
        last_check_thread_elapse = loop_start_time - last_check_thread_time
        if last_check_thread_elapse > check_thread_duration:
            last_check_thread_time = loop_start_time
            if Themis.thread_issue():
                Themis.stop_threading()

        if not thread_check and loop_start_time - t0 > 1.:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({'sense': np.array([1])}, opt='update')  # thread is running
            thread_check = True

        # update command
        last_update_command_elapse = loop_start_time - last_update_command_time
        if last_update_command_elapse > update_command_duration:
            last_update_command_time = loop_start_time
            Themis.update_sense_commands()
            ism.update_roll_pitch_offset(roll_offset=Themis.imu_roll_offset,
                                         pitch_offset=Themis.imu_pitch_offset)

        # get data
        if ism.get_data():
            data_error = False
            try:
                if (np.abs(ism.imu_acceleration) > 1000).any() or (np.abs(ism.imu_angular_rate) > 1000).any() or (np.abs(ism.imu_euler_angles) > 1000).any():
                    data_error = True
                    error_count += error_step
            except:
                traceback.print_exc()
                data_error = True
                error_count += error_step

            if data_error is False:

                this_new_data_time = time.perf_counter()
                last_new_data_elapse = this_new_data_time - last_new_data_time
                if last_new_data_elapse > new_data_duration2:
                    cprint("Delayed %.2f ms" % (1e3 * (last_new_data_elapse - new_data_duration)), 'yellow')
                last_new_data_time = this_new_data_time

                error_count = 0
                for idx in range(3):
                    filtered_accel[idx] = MF.exp_filter(filtered_accel[idx], ism.base_acceleration[idx], 0.1)
                    filtered_omega[idx] = MF.exp_filter(filtered_omega[idx], ism.base_angular_rate[idx], 0.1)
                sense_data = {'imu_acceleration':    filtered_accel,
                              'imu_angular_rate':    filtered_omega,
                              'imu_euler_angles':    ism.base_euler_angles,
                              'imu_rotation_matrix': ism.base_rotation_matrix}
                MM.SENSE_STATE.set(sense_data)
        else:
            error_count += error_step

        if error_count >= error_threshold:
            cprint("IMU ERROR! RESETTING!", 'yellow')
            ism.idle()
            time.sleep(0.1)
            error_count = 0

        # # check time to ensure the thread stays at a consistent running loop
        # loop_elapsed_time = time.perf_counter() - loop_start_time
        # if loop_elapsed_time > loop_duration * 1.5:
        #     cprint("Delayed " + str(1e3 * (loop_elapsed_time - loop_duration))[0:5] + " ms", 'yellow')
        # elif loop_elapsed_time < loop_duration:
        #     # time.sleep(max(0, loop_duration - loop_elapsed_time - 5e-5))
        #     Themis.delay_time(loop_duration - loop_elapsed_time, sim=False)


if __name__ == '__main__':
    try:
        ism = imu_sense_manager.IMUSenseManager(port=IMU_PORT, baudrate=IMU_BAUDRATE)
        main_loop()
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({'sense': np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'sense': np.array([2])}, opt='update')  # thread in error
    finally:
        ism.disconnect()
