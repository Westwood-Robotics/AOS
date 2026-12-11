#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "February 27, 2025"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for communication with DXL actuators
'''

import time
import traceback
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Library.MATH_FUNCTION.math_function as MF
import Library.ROBOT_MODEL.THEMIS_kinematics as KIN
from termcolor import cprint
from Setting.Macros.dxl_macros import *
from Setting.Macros.model_macros import *
from Setting.Macros.constant_macros import *
from Library.DXL_ACTUATOR.dynamixel_sdk import *
from Library.DXL_ACTUATOR import Manager as dxl_actuator_manager


class DXLControlManager(object):
    def __init__(self, chain=None):
        # THEMIS BEAR chain
        self.chain = chain

        # DXL serial port
        self.dxl_baudrate = DXL_BAUDRATE
        if self.chain == CHAIN_HAND_R:
            self.chain_name = 'dxl_right_hand'
            self.chain_string = 'Right Hand'
            self.chain_id = +3
            self.dxl_port = HAND_R_DXL_PORT
            self.dxl_list = HAND_R_DXL_ID_LIST
            self.read_write_frequency = 50
            self.shm_joint_command = MM.RIGHT_HAND_JOINT_COMMAND
            self.shm_joint_state = MM.RIGHT_HAND_JOINT_STATE
            self.shm_dxl_state = MM.RIGHT_HAND_DXL_STATE
        elif self.chain == CHAIN_HAND_L:
            self.chain_name = 'dxl_left_hand'
            self.chain_string = 'Left Hand'
            self.chain_id = -3
            self.dxl_port = HAND_L_DXL_PORT
            self.dxl_list = HAND_L_DXL_ID_LIST
            self.read_write_frequency = 50
            self.shm_joint_command = MM.LEFT_HAND_JOINT_COMMAND
            self.shm_joint_state = MM.LEFT_HAND_JOINT_STATE
            self.shm_dxl_state = MM.LEFT_HAND_DXL_STATE

        # DXL manager
        self.dam = dxl_actuator_manager.DXLActuatorManager(port=self.dxl_port, baudrate=self.dxl_baudrate)

        # DXL info
        self.dxl_num       = len(self.dxl_list)
        self.dxl_num_range = range(self.dxl_num)

        self.dxl_temperatures = np.array([0.] * self.dxl_num)
        self.dxl_voltages     = np.array([0.] * self.dxl_num)
        self.dxl_errors       = np.array([0b10000000] * self.dxl_num)  # 0 bit： Input Voltage
                                                                       # 2 bit： Overheat
                                                                       # 4 bit： Electrical Shock
                                                                       # 5 bit： Overload
                                                                       # 7 bit： Offline

        self.dxl_operating_modes = np.array([-99] * self.dxl_num)
        self.dxl_enable_statuses = np.array([-99] * self.dxl_num)

        self.dxl_proportional_gains = np.array([0] * self.dxl_num)
        self.dxl_derivative_gains   = np.array([0] * self.dxl_num)

        self.dxl_positions  = np.array([0.] * self.dxl_num)
        self.dxl_velocities = np.array([0.] * self.dxl_num)
        self.dxl_currents   = np.array([0.] * self.dxl_num)

        self.joint_positions  = np.array([0.] * self.dxl_num)
        self.joint_velocities = np.array([0.] * self.dxl_num)
        self.joint_torques    = np.array([0.] * self.dxl_num)

        self.idxes_position = np.arange(self.dxl_num * 0, self.dxl_num * 1)
        self.idxes_velocity = np.arange(self.dxl_num * 1, self.dxl_num * 2)
        self.idxes_torque   = np.arange(self.dxl_num * 2, self.dxl_num * 3)
        self.idxes_current  = np.arange(self.dxl_num * 2, self.dxl_num * 3)

        # self.communication_error_count     = 0
        # self.communication_error_threshold = 10
        
        self.update_temperature_and_voltage = False
        self.check_hardware_error           = False

    def initialize(self):
        """
        Initialization
        """
        self.shm_joint_command.set(opt='default')

        for dxl in self.dxl_list:
            self.dam.reboot([dxl])
        time.sleep(1)

        self.check_dxl()
        self.setup_group_sync()
        self.set_enable_status(values=np.array([self.dam.enable_status['disable']] * self.dxl_num))
        self.set_operating_mode(values=np.array([self.dam.operating_mode['current-based position']] * self.dxl_num))
        self.setup_config()

    def check_dxl(self):
        """
        Ping all DXLs
        """
        print()
        for idx, dxl in enumerate(self.dxl_list):
            trial = 0
            print("Pinging DXL %02d ..." % dxl)
            while self.dxl_errors[idx] >> 7 & 1:
                ping_info = self.dam.ping([dxl])
                if ping_info[0][1] == COMM_SUCCESS:
                    cprint("Pinging DXL %02d Succeed." % dxl, 'green')
                    for jdx in range(3):
                        error_info, _ = self.dam.read([dxl], [DXL_REGISTER_HARDWARE_ERROR_STATUS])
                        if error_info[0][0] == 0:
                            if jdx > 0:
                                print("Clearing Error Succeed!")
                            break
                        else:
                            if jdx == 0:
                                cprint("DXL %02d ERROR: " % dxl + self.dam.decode_error(error_info[0][0]) + ". Rebooting Now ...", 'red')
                            elif jdx == 2:
                                cprint("Clearing Error Failed!", 'red')
                                break
                            self.dam.reboot([dxl])
                            time.sleep(1)
                    self.dxl_errors[idx] = error_info[0][0]
                else:
                    trial += 1
                    if trial == 2:
                        cprint("Pinging DXL %02d Failed. Retrying ..." % dxl, 'yellow')
                    elif trial >= 6:
                        cprint("DXL %02d Offline!!!" % dxl, 'red')
                        break
                    time.sleep(0.1)
            print()
            time.sleep(0.1)

        self.set_states()

        val = 0
        for idx in range(self.dxl_num):
            val += self.dxl_errors[idx] & 0b11111111
        if val != 0:
            raise RDS.DXL_ERROR

    def setup_config(self):
        """
        Setup configuration registers
        """
        # return delay time
        # error = self.dam.write(self.dxl_list, [DXL_REGISTER_RETURN_DELAY_TIME], [[DXL[DXL_RETURN_DELAY_TIME][dxl]] for dxl in self.dxl_list])

        # shutdown
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_SHUTDOWN], [[DXL[DXL_SHUTDOWN][dxl]] for dxl in self.dxl_list])

        # position pid
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_POSITION_P_GAIN, DXL_REGISTER_POSITION_I_GAIN, DXL_REGISTER_POSITION_D_GAIN], [DXL[DXL_POSITION_PID][dxl] for dxl in self.dxl_list])
        
        # limit
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_MIN_POSITION_LIMIT, DXL_REGISTER_MAX_POSITION_LIMIT], [DXL[DXL_POSITION_LIMIT][dxl] for dxl in self.dxl_list])
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_CURRENT_LIMIT], [[DXL[DXL_CURRENT_LIMIT][dxl]] for dxl in self.dxl_list])
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_TEMPERATURE_LIMIT], [[DXL[DXL_TEMPERATURE_LIMIT][dxl]] for dxl in self.dxl_list])

        # goal current
        error = self.dam.write(self.dxl_list, [DXL_REGISTER_GOAL_CURRENT], [[DXL[DXL_CURRENT_LIMIT][dxl]] for dxl in self.dxl_list])

        print("Setting Config Succeed.", end='\n\n')

    def setup_group_sync(self):
        """
        Setup group sync
        """
        # operating mode
        self.gsw_operating_mode = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_OPERATING_MODE])
        self.gsr_operating_mode = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_OPERATING_MODE])

        # torque enable
        self.gsw_torque_enable = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_TORQUE_ENABLE])
        self.gsr_torque_enable = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_TORQUE_ENABLE])

        # # position PID
        # self.gsw_position_pid_gains = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_POSITION_D_GAIN, DXL_REGISTER_POSITION_I_GAIN, DXL_REGISTER_POSITION_P_GAIN])

        # position P
        self.gsw_position_p_gain = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_POSITION_P_GAIN])
        self.gsr_position_p_gain = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_POSITION_P_GAIN])

        # position D
        self.gsw_position_d_gain = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_POSITION_D_GAIN])
        self.gsr_position_d_gain = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_POSITION_D_GAIN])

        # goal position
        self.gsw_goal_position = self.dam.sync_write_setup(self.dxl_list, [DXL_REGISTER_GOAL_POSITION])

        # # present velocity, position
        # self.gsr_present_velocity_position = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_PRESENT_VELOCITY, DXL_REGISTER_PRESENT_POSITION])
        
        # present current, velocity, position
        self.gsr_present_current_velocity_position = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_PRESENT_CURRENT, DXL_REGISTER_PRESENT_VELOCITY, DXL_REGISTER_PRESENT_POSITION])

        # present voltage, temperature
        self.gsr_present_voltage_temperature = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_PRESENT_INPUT_VOLTAGE, DXL_REGISTER_PRESENT_TEMPERATURE])

        # hardware error
        self.gsr_hardware_error = self.dam.sync_read_setup(self.dxl_list, [DXL_REGISTER_HARDWARE_ERROR_STATUS])

        print("Setting Group Sync Succeed.", end='\n\n')

    def read_write_dxl(self, positions, p_gains=None, d_gains=None):
        """
        Get joint states and set joint commands
        """
        try:
            if self.check_hardware_error:
                dxl_error_info = self.dam.sync_read(self.gsr_hardware_error)
                if dxl_error_info is not None:
                    for idx, dxl in enumerate(self.dxl_list):
                        self.dxl_errors[idx] = dxl_error_info[idx][0]
                        if self.dxl_errors[idx] != 0:
                            cprint("DXL %02d HARDWARE ERROR!!! Detected Error: " % dxl + self.dam.decode_error(self.dxl_errors[idx]) + ". Rebooting Now ...", 'red')
                            self.dam.reboot([dxl])
                            self.dxl_enable_statuses[idx]    = -99
                            self.dxl_operating_modes[idx]    = -99
                            self.dxl_proportional_gains[idx] = 0
                            self.dxl_derivative_gains[idx]   = 0
                # self.check_hardware_error = False
            elif self.update_temperature_and_voltage:
                dxl_vt_info = self.dam.sync_read(self.gsr_present_voltage_temperature)
                if dxl_vt_info is not None:
                    for idx, dxl in enumerate(self.dxl_list):
                        self.dxl_voltages[idx]     = dxl_vt_info[idx][0] * 0.1
                        self.dxl_temperatures[idx] = dxl_vt_info[idx][1]
                        if self.dxl_temperatures[idx] > 70:
                            cprint("DXL %02d HIGH TERPERATURE!!! " % dxl + "Detected Temperature: {:.2f}°C".format(self.dxl_temperatures[idx]), 'yellow')
                        if self.dxl_voltages[idx] < 3:
                            cprint("DXL %02d LOW VOLTAGE!!! " % dxl + "Detected Voltage: {:.2f}V".format(self.dxl_voltages[idx]), 'yellow')
                # self.update_temperature_and_voltage = False
            else:
                dxl_ivp_info = self.dam.sync_read(self.gsr_present_current_velocity_position)
                if dxl_ivp_info is not None:
                    for idx in self.dxl_num_range:
                        self.dxl_currents[idx]   = MF.exp_filter(self.dxl_currents[idx],   dxl_ivp_info[idx][0], 0.1)
                        self.dxl_velocities[idx] = MF.exp_filter(self.dxl_velocities[idx], dxl_ivp_info[idx][1], 0.1)
                        self.dxl_positions[idx]  = MF.exp_filter(self.dxl_positions[idx],  dxl_ivp_info[idx][2], 0.1)

                    qp, _ = KIN.motor_joint_map(0, self.chain_id, np.array([3., 0.]), np.hstack((self.dxl_positions, self.dxl_velocities, self.dxl_currents)), np.zeros(21))

                    self.joint_positions  = qp[self.idxes_position]
                    self.joint_velocities = qp[self.idxes_velocity]
                    self.joint_torques    = qp[self.idxes_torque]

            self.set_states()

            # goal position
            _, pos_data = KIN.motor_joint_map(0, self.chain_id, np.array([0., 1.]), np.zeros(7), positions)
            self.dam.sync_write(self.gsw_goal_position, [[int(pos)] for pos in pos_data])

            # pd gain
            self.set_pd_gain(p_gains, d_gains)

        except KeyboardInterrupt:
            raise KeyboardInterrupt
        except Exception as error:
            traceback.print_exc()
            cprint("Communication Fail!!!", 'red')

        if self.check_hardware_error:
            self.check_hardware_error = False

        if self.update_temperature_and_voltage:
            self.update_temperature_and_voltage = False

    def set_states(self):
        """
        Set DXL and joint states to shared memory
        """
        dxl_data = {'dxl_positions':    self.dxl_positions,
                    'dxl_velocities':   self.dxl_velocities,
                    'dxl_currents':     self.dxl_currents,
                    'dxl_temperatures': self.dxl_temperatures,
                    'dxl_voltages':     self.dxl_voltages,
                    'dxl_errors':       self.dxl_errors}
        joint_data = {'joint_positions':  self.joint_positions,
                      'joint_velocities': self.joint_velocities,
                      'joint_torques':    self.joint_torques}
        self.shm_dxl_state.set(dxl_data)
        self.shm_joint_state.set(joint_data)

    def set_pd_gain(self, p_values, d_values):
        """
        Set DXL pd gain
        """
        # p gain
        if (self.dxl_proportional_gains != p_values).any():
            p_values = [int(p_values[idx]) for idx in self.dxl_num_range]
            self.dam.sync_write(self.gsw_position_p_gain, [[kp] for kp in p_values])
            # time.sleep(0.01)
            p_gain_info = self.dam.sync_read(self.gsr_position_p_gain)
            if p_gain_info is not None:
                self.dxl_proportional_gains = np.array([val[0] for val in p_gain_info])

            if (self.dxl_proportional_gains != p_values).any():
                print("Setting P Gain Failed. Current P Gain:", self.dxl_proportional_gains, end='\n\n')
            else:
                print("Setting P Gain Succeed. Current P Gain:", self.dxl_proportional_gains, end='\n\n')

        # d gain
        if (self.dxl_derivative_gains != d_values).any():
            d_values = [int(d_values[idx]) for idx in self.dxl_num_range]
            self.dam.sync_write(self.gsw_position_d_gain, [[kd] for kd in d_values])
            # time.sleep(0.01)
            d_gain_info = self.dam.sync_read(self.gsr_position_d_gain)
            if d_gain_info is not None:
                self.dxl_derivative_gains = np.array([val[0] for val in d_gain_info])

            if (self.dxl_derivative_gains != d_values).any():
                print("Setting D Gain Failed. Current D Gain:", self.dxl_derivative_gains, end='\n\n')
            else:
                print("Setting D Gain Succeed. Current D Gain:", self.dxl_derivative_gains, end='\n\n')

    def set_enable_status(self, values):
        """
        Set DXL enable status
        """
        if (self.dxl_enable_statuses != values).any():
            values = [int(values[idx]) for idx in self.dxl_num_range]
            self.dam.sync_write(self.gsw_torque_enable, [[val] for val in values])
            # time.sleep(0.01)
            dxl_enable_info = self.dam.sync_read(self.gsr_torque_enable)
            if dxl_enable_info is not None:
                self.dxl_enable_statuses = np.array([val[0] for val in dxl_enable_info])

            if (self.dxl_enable_statuses != values).any():
                print("Setting Enable Status Failed. Current Enable Status:", self.dxl_enable_statuses, end='\n\n')
            else:
                print("Setting Enable Status Succeed. Current Enable Status:", self.dxl_enable_statuses, end='\n\n')

    def set_operating_mode(self, values):
        """
        Set DXL operating mode
        """
        if (self.dxl_operating_modes != values).any():
            values = [int(values[idx]) for idx in self.dxl_num_range]
            self.dam.sync_write(self.gsw_operating_mode, [[val] for val in values])
            # time.sleep(0.01)
            dxl_mode_info = self.dam.sync_read(self.gsr_operating_mode)
            if dxl_mode_info is not None:
                self.dxl_operating_modes = np.array([val[0] for val in dxl_mode_info])

            if (self.dxl_operating_modes != values).any():
                print("Setting Operating Mode Failed. Current Operating Mode:", self.dxl_operating_modes, end='\n\n')
            else:
                print("Setting Operating Mode Succeed. Current Operating Mode:", self.dxl_operating_modes, end='\n\n')


def main_loop():
    Themis = RDS.RobotDataManager()

    read_write_frequency                     = dcm.read_write_frequency
    check_hardware_error_frequency           = 0.51
    update_temperature_and_voltage_frequency = 1.01
    check_thread_frequency                   = 10.01

    read_write_duration                     = 1. / read_write_frequency
    check_hardware_error_duration           = 1. / check_hardware_error_frequency
    update_temperature_and_voltage_duration = 1. / update_temperature_and_voltage_frequency
    check_thread_duration                   = 1. / check_thread_frequency

    last_read_write_time                     = time.perf_counter()
    last_check_hardware_error_time           = time.perf_counter()
    last_update_temperature_and_voltage_time = time.perf_counter()
    last_check_thread_time                   = time.perf_counter()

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
            if Themis.thread_issue(thread_name=dcm.chain_name):
                Themis.stop_threading()

        if not thread_check and loop_start_time - t0 > 1.:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({dcm.chain_name: np.array([1])}, opt='update')  # thread is running
            thread_check = True
        
        # check hardware error
        last_check_hardware_error_elapse = loop_start_time - last_check_hardware_error_time
        if last_check_hardware_error_elapse > check_hardware_error_duration:
            last_check_hardware_error_time = loop_start_time
            dcm.check_hardware_error = True
            
        # update temperature & voltage
        last_update_temperature_and_voltage_elapse = loop_start_time - last_update_temperature_and_voltage_time
        if last_update_temperature_and_voltage_elapse > update_temperature_and_voltage_duration:
            last_update_temperature_and_voltage_time = loop_start_time
            dcm.update_temperature_and_voltage = True
        
        # read/write DXL
        commands = dcm.shm_joint_command.get()
        
        # need to change mode first before sending command
        dcm.set_operating_mode(values=commands['dxl_operating_modes'])

        dcm.read_write_dxl(positions=commands['goal_joint_positions'],
                           p_gains=commands['dxl_proportional_gains'], d_gains=commands['dxl_derivative_gains'])

        dcm.set_enable_status(values=commands['dxl_enable_statuses'])

        # check time to ensure the thread stays at a consistent running loop
        loop_elapsed_time = time.perf_counter() - loop_start_time
        if loop_elapsed_time > loop_duration2:
            cprint("Delayed %.2f ms" % (1e3 * (loop_elapsed_time - loop_duration)), 'yellow')
        elif loop_elapsed_time < loop_duration:
            # time.sleep(max(0, loop_duration - loop_elapsed_time - 5e-5))
            Themis.delay_time(loop_duration - loop_elapsed_time, sim=False)


if __name__ == '__main__':
    try:
        chain = input("Communicate right hand (rh) or left hand (lh) chain? ")
        if chain == 'rh':
            dcm = DXLControlManager(chain=CHAIN_HAND_R)
        elif chain == 'lh':
            dcm = DXLControlManager(chain=CHAIN_HAND_L)
        dcm.initialize()
        print("====== THEMIS", dcm.chain_string, "DXL Actuator Communication Thread is running at", dcm.read_write_frequency, "Hz... ======")

        main_loop()
    except RDS.DXL_ERROR:
        cprint("DXL IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({dcm.chain_name: np.array([3])}, opt='update')  # DXL in error
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({dcm.chain_name: np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({dcm.chain_name: np.array([2])}, opt='update')  # thread in error
    finally:
        try:
            dcm.set_enable_status([0] * dcm.dxl_num)
        except:
            pass