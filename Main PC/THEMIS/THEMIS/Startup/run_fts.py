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
Script for communication with FTS (FEETECH HD-1910) actuators.
'''

import time
import traceback
import numpy as np
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Library.MATH_FUNCTION.math_function as MF
import Library.FTS_ACTUATOR.FTS_Actuation as ACT
from termcolor import cprint
from Setting.Macros.fts_macros import *
from Setting.Macros.model_macros import *
from Setting.Macros.constant_macros import *
from Library.FTS_ACTUATOR.scservo_sdk import *
from Library.FTS_ACTUATOR import Manager as fts_actuator_manager


class FTSControlManager(object):
    def __init__(self, chain=None):
        # THEMIS hand chain
        self.chain = chain

        # FTS serial port
        self.fts_baudrate = FTS_BAUDRATE
        if self.chain == CHAIN_HAND_R:
            self.chain_name   = 'fts_right_hand' 
            self.chain_string = 'Right Hand'
            self.chain_id = +3
            self.fts_port = HAND_R_FTS_PORT
            self.fts_list = HAND_R_FTS_ID_LIST
            self.read_write_frequency = 100
            self.shm_joint_command    = MM.RIGHT_HAND_JOINT_COMMAND
            self.shm_joint_state      = MM.RIGHT_HAND_JOINT_STATE
            self.shm_fts_state        = MM.RIGHT_HAND_FTS_STATE
        elif self.chain == CHAIN_HAND_L:
            self.chain_name   = 'fts_left_hand' 
            self.chain_string = 'Left Hand'
            self.chain_id = -3
            self.fts_port = HAND_L_FTS_PORT
            self.fts_list = HAND_L_FTS_ID_LIST
            self.read_write_frequency = 100
            self.shm_joint_command    = MM.LEFT_HAND_JOINT_COMMAND
            self.shm_joint_state      = MM.LEFT_HAND_JOINT_STATE
            self.shm_fts_state        = MM.LEFT_HAND_FTS_STATE

        # FTS manager
        self.fam = fts_actuator_manager.FTSActuatorManager(port=self.fts_port, baudrate=self.fts_baudrate)

        # FTS info
        self.fts_num       = len(self.fts_list)
        self.fts_num_range = range(self.fts_num)
        
        self.fts_temperatures = np.zeros(self.fts_num)
        self.fts_voltages     = np.zeros(self.fts_num)
        self.fts_errors       = np.full(self.fts_num, 0b10000000)  # 0 bit: Input Voltage
                                                                                # 1 bit: Angle Sensor
                                                                                # 2 bit: Overheat
                                                                                # 3 bit: Over Current
                                                                                # 5 bit: Overload
                                                                                # 7 bit: Offline
        
        self.fts_operating_modes = np.array([-99] * self.fts_num)
        self.fts_enable_statuses = np.array([-99] * self.fts_num)
        
        self.fts_proportional_gains = np.array([0] * self.fts_num)
        self.fts_derivative_gains   = np.array([0] * self.fts_num)

        self.fts_positions  = np.zeros(self.fts_num)
        self.fts_velocities = np.zeros(self.fts_num)
        self.fts_currents   = np.zeros(self.fts_num)

        self.joint_positions  = np.zeros(self.fts_num)
        self.joint_velocities = np.zeros(self.fts_num)
        self.joint_torques    = np.zeros(self.fts_num)

        self.update_temperature_and_voltage = False
        self.check_hardware_error           = False

        # self.fts_goal_accs = np.array([FTS[FTS_ACC][fts] for fts in self.fts_list])

    def initialize(self):
        """
        Initialization
        """
        self.shm_joint_command.set(opt='default')

        for fts in self.fts_list:
            self.fam.reboot([fts])
        time.sleep(1)
        self.check_fts()
        self.setup_group_sync()
        self.set_enable_status(values=np.array([self.fam.enable_status['disable']] * self.fts_num))
        self.set_operating_mode(values=np.array([self.fam.operating_mode['current-based position']] * self.fts_num))
        self.setup_config()
    
    def check_fts(self):
        """
        Ping all FTSs
        """
        for idx, fts in enumerate(self.fts_list):
            trial = 0
            print("Pinging FTS %03d ..." % fts)
            while self.fts_errors[idx] >> 7 & 1:
                ping_info = self.fam.ping([fts])
                if ping_info[0][1] == COMM_SUCCESS:
                    cprint("Pinging FTS %02d Succeed." % fts, 'green')
                    for retry in range(3):
                        error_info, _ = self.fam.read([fts], [FTS_REGISTER_HARDWARE_ERROR])
                        if error_info[0][0] == 0:
                            if retry > 0:
                                cprint("Clearing Error Succeed!", 'green')
                            break
                        else:
                            if retry == 0:
                                cprint("FTS %03d ERROR: " % fts + self.fam.decode_error(error_info[0][0]) + ". Rebooting Now ...", 'red')
                            elif retry == 2:
                                cprint("Clearing Error Failed!", 'red')
                                break
                            self.fam.reboot([fts])
                            time.sleep(1)
                    self.fts_errors[idx] = error_info[0][0]
                else:
                    trial += 1
                    if trial == 2:
                        cprint("Pinging FTS %03d Failed. Retrying ..." % fts, 'yellow')
                    elif trial >= 6:
                        cprint("FTS %03d Offline!!!" % fts, 'red')
                        break
                    time.sleep(0.1)
            print()
            time.sleep(0.1)

        self.set_states()

        val = sum(self.fts_errors & 0b11111111)
        if val != 0:
            raise RDS.FTS_ERROR


    def setup_config(self):
        """
        Setup configuration registers
        """
        errors = []
        # Position PD
        errors  += self.fam.write(self.fts_list,[FTS_REGISTER_KP,FTS_REGISTER_KD],[FTS[FTS_POSITION_PD][fts] for fts in self.fts_list])

        # Acceleration
        errors  += self.fam.write(self.fts_list,[FTS_REGISTER_ACC],[[FTS[FTS_ACC][fts]] for fts in self.fts_list])
        
        # Goal speed
        errors  += self.fam.write(self.fts_list,[FTS_REGISTER_GOAL_SPEED],[[FTS[FTS_GOAL_SPEED][fts]] for fts in self.fts_list])

        # Position-mode current limit
        errors  += self.fam.write(self.fts_list, [FTS_REGISTER_GOAL_CURRENT], [[FTS[FTS_CURRENT_LIMIT][fts]] for fts in self.fts_list])

        if any(error is None or error != 0 for error in errors):
            raise RDS.FTS_ERROR

        print("Setting Config Succeed.", end="\n\n")

    def setup_group_sync(self):
        """
        Setup group sync
        """
        self.gsw_mode = self.fam.sync_write_setup(self.fts_list, [FTS_REGISTER_MODE])
        self.gsr_mode = self.fam.sync_read_setup(self.fts_list, [FTS_REGISTER_MODE])
        
        # position P
        self.gsw_position_p_gain = self.fam.sync_write_setup(self.fts_list,[FTS_REGISTER_KP])
        self.gsr_position_p_gain = self.fam.sync_read_setup(self.fts_list,[FTS_REGISTER_KP])
        
        # position D
        self.gsw_position_d_gain = self.fam.sync_write_setup(self.fts_list,[FTS_REGISTER_KD])
        self.gsr_position_d_gain = self.fam.sync_read_setup(self.fts_list,[FTS_REGISTER_KD])
        
        # torque enable
        self.gsw_torque_enable = self.fam.sync_write_setup(self.fts_list, [FTS_REGISTER_TORQUE_ENABLE])
        self.gsr_torque_enable = self.fam.sync_read_setup(self.fts_list, [FTS_REGISTER_TORQUE_ENABLE])

        # goal position
        self.gsw_goal_position = self.fam.sync_write_setup(self.fts_list, [FTS_REGISTER_GOAL_POSITION])
        
        # goal position (Ex: acc + position + torque + speed — required by constant-force servos)
        self.gsw_goal_position_ex = self.fam.sync_write_setup(self.fts_list, [FTS_REGISTER_ACC,FTS_REGISTER_GOAL_POSITION,FTS_REGISTER_GOAL_CURRENT,FTS_REGISTER_GOAL_SPEED])
        self.gsr_goal_position_ex = self.fam.sync_read_setup(self.fts_list, [FTS_REGISTER_ACC,FTS_REGISTER_GOAL_POSITION,FTS_REGISTER_GOAL_CURRENT,FTS_REGISTER_GOAL_SPEED])

        # present voltage, temperature
        self.gsr_present_voltage_temperature = self.fam.sync_read_setup(self.fts_list,[FTS_REGISTER_PRESENT_VOLTAGE,FTS_REGISTER_PRESENT_TEMPERATURE,],)

        # present current, velocity, position
        self.gsr_present_current_velocity_position = self.fam.sync_read_setup(self.fts_list,[FTS_REGISTER_PRESENT_CURRENT,FTS_REGISTER_PRESENT_SPEED,FTS_REGISTER_PRESENT_POSITION],)

        # Present load / effort , Moving flag
        self.gsr_present_load_moving = self.fam.sync_read_setup(self.fts_list,[FTS_REGISTER_PRESENT_EFFORT,FTS_REGISTER_MOVING],)
        
        # hardware error
        self.gsr_hardware_error = self.fam.sync_read_setup(self.fts_list, [FTS_REGISTER_HARDWARE_ERROR])
        
        print("Setting Group Sync Succeed.", end='\n\n')

    def read_write_fts(self, positions,p_gains, d_gains):
        """
        Get joint states and set joint commands
        """
        try:
            if self.check_hardware_error:
                fts_error_info = self.fam.sync_read(self.gsr_hardware_error)
                if fts_error_info is None:
                    self.fts_errors[:] = 0b10000000
                    cprint("FTS hardware error sync read failed!", "red")
                else:
                    for idx, fts in enumerate(self.fts_list):
                        err = fts_error_info[idx][0]
                        self.fts_errors[idx] = err
                        if err != 0:
                            cprint("FTS %03d ERROR: " % fts + self.fam.decode_error(err) + ". Rebooting Now ...", 'red')
                            self.fam.reboot([fts])
                            self.fts_enable_statuses[idx] = -99
                            self.fts_operating_modes[idx] = -99
                self.check_hardware_error = False
            elif self.update_temperature_and_voltage:
                fts_vt_info = self.fam.sync_read(self.gsr_present_voltage_temperature)
                if fts_vt_info is not None:
                    vt = np.asarray(fts_vt_info)
                    self.fts_voltages     = vt[:, 0] * FTS_VOLTAGE_UNIT
                    self.fts_temperatures = vt[:, 1]
                    
                    for idx, fts in enumerate(self.fts_list):
                        if self.fts_temperatures[idx] > 70:
                            cprint("FTS %03d HIGH TEMPERATURE!!! " % fts + "Detected Temperature: {:.2f}°C".format(self.fts_temperatures[idx]), 'yellow')
                        if self.fts_voltages[idx] < 3:
                            cprint("FTS %03d LOW VOLTAGE!!! " % fts + "Detected Voltage: {:.2f}V".format(self.fts_voltages[idx]), 'yellow')
                self.update_temperature_and_voltage = False
            else:
                fts_ivp_info = self.fam.sync_read(self.gsr_present_current_velocity_position)
                if fts_ivp_info is not None:
                    ivp   = np.asarray(fts_ivp_info)
                    motor = self.fam.decode_feedback(np.hstack((ivp[:, 2],ivp[:, 1], ivp[:, 0], )))

                    for idx in self.fts_num_range:
                        self.fts_positions[idx]  = MF.exp_filter(self.fts_positions[idx],  motor[idx],                    0.1)
                        self.fts_velocities[idx] = MF.exp_filter(self.fts_velocities[idx], motor[self.fts_num + idx],     0.1)
                        self.fts_currents[idx]   = MF.exp_filter(self.fts_currents[idx],   motor[2 * self.fts_num + idx], 0.1)

                    qp, _ = ACT.motor_joint_map(0, self.chain_id, np.array([3., 0.]), np.hstack((self.fts_positions, self.fts_velocities, self.fts_currents)), np.zeros(21))

                    self.joint_positions  = qp[:self.fts_num]
                    self.joint_velocities = qp[self.fts_num:2 * self.fts_num]
                    self.joint_torques    = qp[2 * self.fts_num:3 * self.fts_num]

            self.set_states()

            # velocity   = np.full(self.fts_num, 20)
            # torques    = np.full(self.fts_num, 5)
            # goal position
            if np.all(self.fts_enable_statuses == self.fam.enable_status['enable']):
                _, pos_data = ACT.motor_joint_map(0, self.chain_id, np.array([0., 1.]), np.zeros(7), positions)
                # print(f"pos_data={pos_data}")
                # self.fam.sync_write(self.gsw_goal_position, [[int(pos)] for pos in pos_data])
                # [position(rad) | velocity(rad/s) | torque(N*m)]
                # _, motor_commands = ACT.motor_joint_map(0, self.chain_id, np.array([3., 1.]), np.zeros(21), np.hstack((positions, velocity, torques)))
                goal_data = [[int(FTS[FTS_ACC][fts]),int(pos_data[idx]),int(FTS[FTS_CURRENT_LIMIT][fts]),int(FTS[FTS_GOAL_SPEED][fts])] for idx, fts in enumerate(self.fts_list)]
                # # One contiguous write per motor: acc + position + current + speed.
                # goal_data = [[int(self.fts_goal_accs[idx]), int(motor_commands[idx]), int(motor_commands[2 * self.fts_num + idx]), int(motor_commands[self.fts_num + idx])] for idx in self.fts_num_range]
                self.fam.sync_write(self.gsw_goal_position_ex, goal_data)
                
            # pd gain
            self.set_pd_gain(p_gains, d_gains)
            
        except KeyboardInterrupt:
            raise 
        except Exception:
            traceback.print_exc()
            cprint("Communication Fail!!!", 'red')
            raise 

    def set_states(self):
        """
        Set FTS and joint states to shared memory
        """
        fts_data = {
                    'fts_positions':    self.fts_positions,
                    'fts_velocities':   self.fts_velocities,
                    'fts_currents':     self.fts_currents,
                    'fts_temperatures': self.fts_temperatures,
                    'fts_voltages':     self.fts_voltages,
                    'fts_errors':       self.fts_errors}
        joint_data = {
                        'joint_positions':  self.joint_positions,
                        'joint_velocities': self.joint_velocities,
                        'joint_torques':    self.joint_torques}
        self.shm_fts_state.set(fts_data)
        self.shm_joint_state.set(joint_data)

    def set_pd_gain(self, p_values, d_values):
        """
        Set FTS pd gain
        """
        
        # p gain
        if (self.fts_proportional_gains != p_values).any():
            self.fam.sync_write(self.gsw_position_p_gain, [[int(kp)] for kp in p_values])
            p_gain_info = self.fam.sync_read(self.gsr_position_p_gain)
            if p_gain_info is not None:
                self.fts_proportional_gains = np.array([val[0] for val in p_gain_info])

            if (self.fts_proportional_gains != p_values).any():
                print("Setting P Gain Failed. Current P Gain:", self.fts_proportional_gains, end='\n\n')
            else:
                print("Setting P Gain Succeed. Current P Gain:", self.fts_proportional_gains, end='\n\n')

        # d gain
        if (self.fts_derivative_gains != d_values).any():
            self.fam.sync_write(self.gsw_position_d_gain, [[int(kd)] for kd in d_values])
            d_gain_info = self.fam.sync_read(self.gsr_position_d_gain)
            if d_gain_info is not None:
                self.fts_derivative_gains = np.array([val[0] for val in d_gain_info])

            if (self.fts_derivative_gains != d_values).any():
                print("Setting D Gain Failed. Current D Gain:", self.fts_derivative_gains, end='\n\n')
            else:
                print("Setting D Gain Succeed. Current D Gain:", self.fts_derivative_gains, end='\n\n')

    def set_enable_status(self, values):
        """
        Set FTS enable status
        """
        values = np.asarray(values, dtype=int)
        if (self.fts_enable_statuses != values).any():
            self.fam.sync_write(self.gsw_torque_enable, [[int(val)] for val in values])
            enable_info= self.fam.sync_read(self.gsr_torque_enable)
            if enable_info is not None:
                self.fts_enable_statuses = np.array([val[0] for val in enable_info])

            if (self.fts_enable_statuses != values).any():
                print("Setting Enable Status Failed. Current Enable Status:", self.fts_enable_statuses, end='\n\n')
            else:
                print("Setting Enable Status Succeed. Current Enable Status:", self.fts_enable_statuses, end='\n\n')

    def set_operating_mode(self, values):
        """
        Set FTS operating mode
        """
        if (self.fts_operating_modes != values).any():
            values = [int(values[idx]) for idx in self.fts_num_range]
            self.fam.sync_write(self.gsw_mode, [[val] for val in values])
            time.sleep(0.02)
            fts_mode_info = self.fam.sync_read(self.gsr_mode)
            if fts_mode_info is not None:
                self.fts_operating_modes = np.array([val[0] for val in fts_mode_info])

            if (self.fts_operating_modes != values).any():
                print("Setting Mode Failed. Current Mode:", self.fts_operating_modes, end='\n\n')
            else:
                print("Setting Mode Succeed. Current Mode:", self.fts_operating_modes, end='\n\n')


def main_loop():
    Themis = RDS.RobotDataManager()

    read_write_frequency = fcm.read_write_frequency
    check_hardware_error_frequency = 0.51
    update_temperature_and_voltage_frequency = 1.01
    check_thread_frequency = 10.01

    read_write_duration                     = 1. / read_write_frequency
    check_hardware_error_duration           = 1. / check_hardware_error_frequency
    update_temperature_and_voltage_duration = 1. / update_temperature_and_voltage_frequency
    check_thread_duration                   = 1. / check_thread_frequency

    last_read_write_time = time.perf_counter()
    last_check_thread_time = time.perf_counter()
    last_update_temperature_and_voltage_time = time.perf_counter()
    last_check_hardware_error_time = time.perf_counter()

    loop_duration  = read_write_duration
    loop_duration2 = loop_duration * 1.5

    thread_check = False

    t0 = time.perf_counter()
    while True:
        # time info
        loop_start_time = time.perf_counter()

        # check threading issue
        last_check_thread_elapse = loop_start_time - last_check_thread_time
        if last_check_thread_elapse > check_thread_duration:
            last_check_thread_time = loop_start_time
            if Themis.thread_issue(thread_name=fcm.chain_name):
                Themis.stop_threading()
                
        
        if not thread_check and loop_start_time - t0 > 1.:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({fcm.chain_name: np.array([1])}, opt='update')  # thread is running
            thread_check = True
                
        # check hardware error
        last_check_hardware_error_elapse = loop_start_time - last_check_hardware_error_time
        if last_check_hardware_error_elapse > check_hardware_error_duration:
            last_check_hardware_error_time = loop_start_time
            fcm.check_hardware_error = True
            
        # update temperature & voltage
        last_update_temperature_and_voltage_elapse = loop_start_time - last_update_temperature_and_voltage_time
        if last_update_temperature_and_voltage_elapse > update_temperature_and_voltage_duration:
            last_update_temperature_and_voltage_time = loop_start_time
            fcm.update_temperature_and_voltage = True


        # read/write FTS
        commands = fcm.shm_joint_command.get()
        fcm.set_enable_status(values=commands['fts_enable_statuses'])
        fcm.read_write_fts(positions=commands['goal_joint_positions'],p_gains=commands['fts_proportional_gains'], d_gains=commands['fts_derivative_gains'])
        # check time to ensure the thread stays at a consistent running loop
        loop_elapsed_time = time.perf_counter() - loop_start_time
        if loop_elapsed_time > loop_duration2:
            cprint("Delayed %.2f ms" % (1e3 * (loop_elapsed_time - loop_duration)), 'yellow')
        elif loop_elapsed_time < loop_duration:
            Themis.delay_time(loop_duration - loop_elapsed_time, sim=False)


if __name__ == '__main__':
    try:
        chain = input("Communicate right hand (rh) or left hand (lh) chain? ")
        if chain == 'rh':
            fcm = FTSControlManager(chain=CHAIN_HAND_R)
        elif chain == 'lh':
            fcm = FTSControlManager(chain=CHAIN_HAND_L)
        fcm.initialize()
        print("====== THEMIS", fcm.chain_string, "FTS Actuator Communication Thread is running at", fcm.read_write_frequency, "Hz... ======")

        main_loop()
    except RDS.FTS_ERROR:
        traceback.print_exc()
        cprint("FTS IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({fcm.chain_name: np.array([3])}, opt='update')  # FTS in error
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({fcm.chain_name: np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({fcm.chain_name: np.array([2])}, opt='update')  # thread in error
    finally:
        try:
            fcm.fam.port_handler.is_using = False
            fcm.set_enable_status([0] * fcm.fts_num)
            fcm.fam.close_port()
        except Exception:
            pass
