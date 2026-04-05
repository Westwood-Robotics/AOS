#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 26, 2023"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
User Input
'''

import os
import time
import select
import subprocess
import traceback
import tty, sys, termios
import Setting.robot_data as RDS
import Startup.memory_manager as MM
import Play.Navigation.memory_manager as MMN
import Play.Manipulation.memory_manager as MMM
import Play.Manipulation.memory_manager as Manipulation
import Library.MATH_FUNCTION.math_function as MF
from Play.config import *
from collections import defaultdict
from termcolor import colored, cprint
from Play.Command.command_macros import *


class UserCommand(object):
    def __init__(self, robot=RDS.RobotDataManager(), controller='keyboard', command_frequency=20, display_frequency=10):
        # robot class
        self.robot = robot

        # setup
        self.controller = controller
        self.loop_freq  = command_frequency
        self.display_dt = 1 / display_frequency
        self.last_display_time = time.perf_counter()
        self.loop_count = 0

        # user command
        self.in_operate = True
        self.in_recover = False

        # navigation command
        self.navigation_mode = False
        self.apf_mode = False
        self.apf_walk = False
        self.navigation_stand = False
        self.HEAD_PITCH = 0.0
        self.HEAD_YAW   = 0.0
        self.HEAD_PITCH_FILTERED = 0.0
        self.HEAD_YAW_FILTERED   = 0.0
        self.Manipulation_command= 0
        self.headmove = False

        # operate parameter
        self.mode        = STAND
        self.target_mode = STAND
        self.mode_name   = {STAND: 'STAND',
                            WALK:    'WALK'}
        self.parameter = defaultdict(lambda: defaultdict(int))
        for idx in PARAMETER_ID_LIST:
            self.parameter[idx]['value_raw']    = PARAMETER_DEFAULT[idx]
            self.parameter[idx]['value']        = PARAMETER_DEFAULT[idx]
            self.parameter[idx]['value_filter'] = PARAMETER_DEFAULT[idx]

        self.posture_id = -1
        self.posture_start_time = 0

        # misc
        self.tol         = 1e-3
        self.screen_flag = True if 'Themis' in subprocess.check_output(["screen -ls; true"], shell=True).decode("utf-8") else False

        # initialize the controller
        if self.controller == 'keyboard':
            self.filedes = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin)
            print("Press any key to continue!")
            cmd = sys.stdin.read(1)[0]
            termios.tcflush(sys.stdin, termios.TCIOFLUSH)  # clear buffer
        elif self.controller == 'gamepad':
            Themis.update_gamepad_states()

    def terminate(self):
        if self.controller == 'keyboard':
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.filedes)
        elif self.controller == 'gamepad':
            pass

    def update(self):
        if self.in_recover:
            self.recover()
        elif self.in_operate:
            self.operate()

        self.set_command()

        if time.perf_counter() - self.posture_start_time > 1.:
            self.posture_id = -1

            if 80 <= self.Manipulation_command <= 89:
                self.Manipulation_command = 0

        if time.perf_counter() - self.last_display_time > self.display_dt:
            self.last_display_time = time.perf_counter()
            self.display()

        self.loop_count = 0 if self.loop_count > 1e8 else self.loop_count + 1

    def recover(self):
        self.in_recover = False
        for idx in PARAMETER_ID_LIST:
            if self.mode in PARAMETER_MODE_LIST[idx]:
                if PARAMETER_RECOVER[idx] == 'y':
                    if np.abs(PARAMETER_DEFAULT[idx] - self.parameter[idx]['value_raw']) > self.tol:
                        self.in_recover = True
                        if self.loop_count % int(self.loop_freq / 20) == 0:  # 20 Hz max
                            self.parameter[idx]['value_raw'] = PARAMETER_DEFAULT[idx] if np.abs(PARAMETER_DEFAULT[idx] - self.parameter[idx]['value_raw']) < PARAMETER_INCREMENT[idx] else self.parameter[idx]['value_raw'] + np.sign(PARAMETER_DEFAULT[idx] - self.parameter[idx]['value_raw']) * PARAMETER_INCREMENT[idx]
                            self.parameter[idx]['value'] = self.parameter[idx]['value_raw']
                        termios.tcflush(sys.stdin, termios.TCIOFLUSH)  # clear buffer

        if self.in_recover is False:
            if self.mode != self.target_mode:
                time.sleep(0.5)
                self.mode = self.target_mode

    def operate(self):
        data = MM.LOCOMOTION_REFERENCE.get()

        if self.controller == 'keyboard':
            # read keyboard
            is_input, _, _ = select.select([sys.stdin], [], [], 0.01)  # adding timeout to this keyboard input
            cmd = sys.stdin.read(1)[0] if is_input else None

            if cmd == 'r':
                self.in_recover = True

            if cmd == ' ':
                is_input, _, _ = select.select([sys.stdin], [], [], 0.2)
                cmd = sys.stdin.read(1)[0] if is_input else None
                if cmd == '0':
                    self.target_mode = STAND
                elif cmd == '1':
                    self.target_mode = WALK
            # elif cmd == "2":
            #     self.posture_id = 11
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "3":
            #     self.posture_id = 12
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "4":
            #     self.posture_id = 13
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "5":
            #     self.posture_id = 14
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "6":
            #     self.posture_id = 15
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "7":
            #     self.posture_id = 16
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "8":
            #     self.posture_id = 17
            #     self.posture_start_time = time.perf_counter()
            # elif cmd == "9":
            #     self.posture_id = 18
            #     self.posture_start_time = time.perf_counter()

            termios.tcflush(sys.stdin, termios.TCIOFLUSH)  # clear buffer

            for idx in PARAMETER_ID_LIST:
                if self.mode in PARAMETER_MODE_LIST[idx] and self.mode == data['locomotion_mode']:
                    if cmd == PARAMETER_BUTTON_PLUS[idx] and PARAMETER_MAX[idx] - self.parameter[idx]['value_raw'] > self.tol:
                        self.parameter[idx]['value_raw'] += PARAMETER_INCREMENT[idx]
                    elif cmd == PARAMETER_BUTTON_MINUS[idx] and self.parameter[idx]['value_raw'] - PARAMETER_MIN[idx] > self.tol:
                        self.parameter[idx]['value_raw'] -= PARAMETER_INCREMENT[idx]
        elif self.controller == 'gamepad':
            Themis.update_gamepad_states()

            if Themis.gamepad['STAND']:
                 self.target_mode = STAND
                 self.Manipulation_command= 0
                 self.headmove=False
                 
            elif Themis.gamepad['WALK']:
                 self.target_mode = WALK

            if Themis.gamepad['NAVIGATION']:
                self.navigation_mode = True
                MMN.NAVIGATION_COMMAND.set({'navigation_mode': np.array([1.0])})
            
            if Themis.gamepad['APF']:
                self.apf_mode = True
            
            if Themis.gamepad['ST']:
                # if Themis.gamepad['BK']:
                #     self.target_mode = STAND
                # elif Themis.gamepad['Y']:
                #     self.target_mode = WALK

                #control state while navigation
                if self.navigation_mode == True:
                    if Themis.gamepad['BK']:
                        self.navigation_stand = True
                
                #control state while apf
                if self.apf_mode == True:
                    if Themis.gamepad['Y']:
                        self.apf_walk = True
                    elif Themis.gamepad['A']:
                        self.apf_walk = False


                if self.mode == WALK:
                    if Themis.gamepad['LSP'] and PARAMETER_MAX[FOOT_YAW_LEFT] - self.parameter[FOOT_YAW_LEFT]['value_raw'] > self.tol:
                        self.parameter[FOOT_YAW_LEFT]['value_raw'] += PARAMETER_INCREMENT[FOOT_YAW_LEFT]
                    elif Themis.gamepad['LSM'] and self.parameter[FOOT_YAW_LEFT]['value_raw'] - PARAMETER_MIN[FOOT_YAW_LEFT] > self.tol:
                        self.parameter[FOOT_YAW_LEFT]['value_raw'] -= PARAMETER_INCREMENT[FOOT_YAW_LEFT]

                    if Themis.gamepad['RSP'] and PARAMETER_MAX[FOOT_YAW_RIGHT] - self.parameter[FOOT_YAW_RIGHT]['value_raw'] > self.tol:
                        self.parameter[FOOT_YAW_RIGHT]['value_raw'] += PARAMETER_INCREMENT[FOOT_YAW_RIGHT]
                    elif Themis.gamepad['RSM'] and self.parameter[FOOT_YAW_RIGHT]['value_raw'] - PARAMETER_MIN[FOOT_YAW_RIGHT] > self.tol:
                        self.parameter[FOOT_YAW_RIGHT]['value_raw'] -= PARAMETER_INCREMENT[FOOT_YAW_RIGHT]

                    if Themis.gamepad['U'] and PARAMETER_MAX[FOOT_CLEARANCE_X] - self.parameter[FOOT_CLEARANCE_X]['value_raw'] > self.tol:
                        self.parameter[FOOT_CLEARANCE_X]['value_raw'] += PARAMETER_INCREMENT[FOOT_CLEARANCE_X]
                    elif Themis.gamepad['D'] and self.parameter[FOOT_CLEARANCE_X]['value_raw'] - PARAMETER_MIN[FOOT_CLEARANCE_X] > self.tol:
                        self.parameter[FOOT_CLEARANCE_X]['value_raw'] -= PARAMETER_INCREMENT[FOOT_CLEARANCE_X]

                    if Themis.gamepad['R'] and PARAMETER_MAX[FOOT_CLEARANCE_Y] - self.parameter[FOOT_CLEARANCE_Y]['value_raw'] > self.tol:
                        self.parameter[FOOT_CLEARANCE_Y]['value_raw'] += PARAMETER_INCREMENT[FOOT_CLEARANCE_Y]
                    elif Themis.gamepad['L'] and self.parameter[FOOT_CLEARANCE_Y]['value_raw'] - PARAMETER_MIN[FOOT_CLEARANCE_Y] > self.tol:
                        self.parameter[FOOT_CLEARANCE_Y]['value_raw'] -= PARAMETER_INCREMENT[FOOT_CLEARANCE_Y]
            else:
                if Themis.gamepad['BK']:
                    self.in_recover = True
                # elif Themis.gamepad['A'] and Themis.gamepad['D']:
                #     self.posture_id = 18
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['U']:
                #     self.posture_id = 11
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['A']:
                #     self.posture_id = 12
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['L']:
                #     self.posture_id = 13
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['R']:
                #     self.posture_id = 14
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['B']:
                #     self.posture_id = 15
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['A']:
                #     self.posture_id = 16
                #     self.posture_start_time = time.perf_counter()
                # elif Themis.gamepad['B']:
                #     self.posture_id = 17
                #     self.posture_start_time = time.perf_counter()

                if data['locomotion_mode'] == STAND:
                    self.parameter[COM_POSITION_Y]['value_raw'] = self.axis2value(-Themis.gamepad['LX'], PARAMETER_MAX[COM_POSITION_Y], PARAMETER_MIN[COM_POSITION_Y])
                    self.parameter[COM_POSITION_Z]['value_raw'] = self.axis2value( Themis.gamepad['LY'], PARAMETER_MAX[COM_POSITION_Z], PARAMETER_MIN[COM_POSITION_Z])

                    self.parameter[BASE_ORIENTATION_X]['value_raw'] = self.axis2value(Themis.gamepad['RX'], PARAMETER_MAX[BASE_ORIENTATION_X], PARAMETER_MIN[BASE_ORIENTATION_X])
                    self.parameter[BASE_ORIENTATION_Y]['value_raw'] = self.axis2value(Themis.gamepad['RY'], PARAMETER_MAX[BASE_ORIENTATION_Y], PARAMETER_MIN[BASE_ORIENTATION_Y])
                    if (Themis.gamepad['LSZ'] or Themis.gamepad['RSP']) and PARAMETER_MAX[BASE_ORIENTATION_Z] - self.parameter[BASE_ORIENTATION_Z]['value_raw'] > self.tol:
                        self.parameter[BASE_ORIENTATION_Z]['value_raw'] += PARAMETER_INCREMENT[BASE_ORIENTATION_Z]
                    elif (Themis.gamepad['RSZ'] or Themis.gamepad['RSM']) and self.parameter[BASE_ORIENTATION_Z]['value_raw'] - PARAMETER_MIN[BASE_ORIENTATION_Z] > self.tol:
                        self.parameter[BASE_ORIENTATION_Z]['value_raw'] -= PARAMETER_INCREMENT[BASE_ORIENTATION_Z]
                else:
                    # self.parameter[COM_VELOCITY_X]['value_raw'] = self.axis2value(Themis.gamepad['LY'], PARAMETER_MAX[COM_VELOCITY_X], PARAMETER_MIN[COM_VELOCITY_X])
                    # self.parameter[COM_VELOCITY_Y]['value_raw'] = self.axis2value(-Themis.gamepad['LX'], PARAMETER_MAX[COM_VELOCITY_Y], PARAMETER_MIN[COM_VELOCITY_Y])
                    
                    self.parameter[COM_VELOCITY_X]['value_raw'] = MF.linear_interp( Themis.gamepad['LY'], np.array([-1, -0.2, +0.2, +1]), np.array([PARAMETER_MIN[COM_VELOCITY_X], 0., 0., PARAMETER_MAX[COM_VELOCITY_X]]), 2)
                    self.parameter[COM_VELOCITY_Y]['value_raw'] = MF.linear_interp(-Themis.gamepad['LX'], np.array([-1, -0.4, +0.4, +1]), np.array([PARAMETER_MIN[COM_VELOCITY_Y], 0., 0., PARAMETER_MAX[COM_VELOCITY_Y]]), 2)

                    if Themis.gamepad['LSZ'] > 0:
                        self.parameter[BASE_YAW_RATE]['value_raw'] =  self.axis2value(Themis.gamepad['LSZ'], PARAMETER_MAX[BASE_YAW_RATE], 0)
                    elif Themis.gamepad['RSZ'] > 0:
                        self.parameter[BASE_YAW_RATE]['value_raw'] = -self.axis2value(Themis.gamepad['RSZ'], PARAMETER_MAX[BASE_YAW_RATE], 0)
                    else:
                        self.parameter[BASE_YAW_RATE]['value_raw'] = 0

                    # if Themis.gamepad['RSP']:
                    #     self.parameter[BASE_YAW_RATE]['value_raw'] = PARAMETER_MAX[BASE_YAW_RATE]
                    # elif Themis.gamepad['RSM']:
                    #     self.parameter[BASE_YAW_RATE]['value_raw'] = PARAMETER_MIN[BASE_YAW_RATE]
                    # else:
                    #     self.parameter[BASE_YAW_RATE]['value_raw'] = 0
                    
            if self.navigation_mode:

                #get raw_data from right joystick
                navigation_command = MMN.NAVIGATION_COMMAND.get()
                head_yaw = navigation_command['head_yaw'][0]
                head_pitch = navigation_command['head_pitch'][0]

                self.HEAD_PITCH = self.axis2value(Themis.gamepad['RY'] + head_pitch, 0.0, -0.9)
                self.HEAD_YAW   = self.axis2value(Themis.gamepad['RX'] + head_yaw,   1.0, -1.0)

                if Themis.gamepad['LSZ'] > 0:
                    self.parameter[BASE_YAW_RATE]['value_raw'] =  self.axis2value(Themis.gamepad['LSZ'], PARAMETER_MAX[BASE_YAW_RATE], 0)
                elif Themis.gamepad['RSZ'] > 0:
                    self.parameter[BASE_YAW_RATE]['value_raw'] = -self.axis2value(Themis.gamepad['RSZ'], PARAMETER_MAX[BASE_YAW_RATE], 0)
                else:
                    self.parameter[BASE_YAW_RATE]['value_raw'] = 0

            if Themis.gamepad['U'] and 0.5 - self.parameter[HEAD_PITCH]['value_raw'] > self.tol:
                self.parameter[HEAD_PITCH]['value_raw'] += PARAMETER_INCREMENT[HEAD_PITCH]
            elif Themis.gamepad['D'] and self.parameter[HEAD_PITCH]['value_raw'] - (-1.1) > self.tol:
                self.parameter[HEAD_PITCH]['value_raw'] -= PARAMETER_INCREMENT[HEAD_PITCH]
            
            if Themis.gamepad['L'] and 1.0 - self.parameter[HEAD_YAW]['value_raw'] > self.tol:
                self.parameter[HEAD_YAW]['value_raw'] += PARAMETER_INCREMENT[HEAD_YAW]
            elif Themis.gamepad['R'] and self.parameter[HEAD_YAW]['value_raw'] - (-1.0) > self.tol:
                self.parameter[HEAD_YAW]['value_raw'] -= PARAMETER_INCREMENT[HEAD_YAW]
            
            self.HEAD_PITCH = self.parameter[HEAD_PITCH]['value_raw']
            self.HEAD_YAW   = self.parameter[HEAD_YAW]['value_raw']
            
        data = MMM.MANIPULATION_STATUS.get()
        if self.mode == STAND and (data['status'] != 0):
            data = MM.MANIPULATION_COMMAND.get()
            self.parameter[COM_POSITION_Z]['value_raw']     = data['com_position_change'][2]
            self.parameter[BASE_ORIENTATION_Y]['value_raw'] = data['base_euler_angle_change'][1]
            
        for idx in PARAMETER_ID_LIST:
            self.parameter[idx]['value'] = self.parameter[idx]['value_raw']

        if self.mode != STAND:
            PARAMETER_MAX[COM_VELOCITY_X] = COM_VELOCITY_LIMIT[self.mode][0]
            PARAMETER_MIN[COM_VELOCITY_X] = COM_VELOCITY_LIMIT[self.mode][1]
            PARAMETER_MAX[COM_VELOCITY_Y] = COM_VELOCITY_LIMIT[self.mode][2]
            PARAMETER_MIN[COM_VELOCITY_Y] = COM_VELOCITY_LIMIT[self.mode][3]

        if self.target_mode == STAND:
            if self.mode != STAND:
                self.in_recover = True
        else:
            if self.mode == STAND:
                self.in_recover = True
            else:
                if COM_VELOCITY_LIMIT[self.target_mode][1]-0.01 <= self.parameter[COM_VELOCITY_X]['value_raw'] <= COM_VELOCITY_LIMIT[self.target_mode][0]+0.01 and COM_VELOCITY_LIMIT[self.target_mode][3]-0.01 <= self.parameter[COM_VELOCITY_Y]['value_raw'] <= COM_VELOCITY_LIMIT[self.target_mode][2]+0.01:
                    self.mode = self.target_mode
                else:
                    self.target_mode = self.mode

    def set_command(self):
        # mmm=MM.HEAD_JOINT_STATE.get()
        # print("ssss",mmm['camera_yaw_rad'][0],mmm['camera_yaw_rad'][1])
        # man=Manipulation.MANIPULATION_STATUS.get()
        # obj=Manipulation.GRASP_POINTS_STATE.get()
        # head_yaw = obj['camera_yaw_rad'][0]
        # head_pitch = obj['camera_pitch_rad'][0]
        # print("head by mode",head_yaw ,head_pitch)

        if self.navigation_mode or self.headmove:
            obj = Manipulation.GRASP_POINTS_STATE.get()
            head_yaw = obj['camera_yaw_rad'][0]
            head_pitch = obj['camera_pitch_rad'][0]
            head_yaw = max(-1.2,min(1.2,head_yaw))
            head_pitch = max(-1.0,min(1.0,head_pitch))

            self.HEAD_YAW_FILTERED   = MF.exp_filter(self.HEAD_YAW_FILTERED,   head_yaw,   0.90)
            self.HEAD_PITCH_FILTERED = MF.exp_filter(self.HEAD_PITCH_FILTERED, head_pitch, 0.90)
          
        else:
            self.HEAD_PITCH_FILTERED = MF.exp_filter(self.HEAD_PITCH_FILTERED, self.HEAD_PITCH, 0.90)
            self.HEAD_YAW_FILTERED   = MF.exp_filter(self.HEAD_YAW_FILTERED,   self.HEAD_YAW,   0.90)

        head_pose = [self.HEAD_YAW_FILTERED, self.HEAD_PITCH_FILTERED]

        Themis.goal_joint_position[JOINT_HEAD_YAW] = head_pose[0]
        Themis.goal_joint_position[JOINT_HEAD_PITCH] = head_pose[1]
        Themis.set_joint_positions(chains=[CHAIN_HEAD])

        navigation_command = MMN.NAVIGATION_COMMAND.get()

        horizontal_velocity = navigation_command['horizontal_velocity']
        navigation_yaw_rate = navigation_command['yaw_rate']
        in_aviliable_area   = navigation_command['in_avaliable_region']
        navigation_status   = navigation_command['navigation_status']
        navigation          = navigation_command['navigation']
        horizontal_velocity_apf = navigation_command['horizontal_velocity_apf']

        for idx in PARAMETER_ID_LIST:
            self.parameter[idx]['value_filter'] = MF.exp_filter(self.parameter[idx]['value_filter'], self.parameter[idx]['value'], 0.90)

        #under navigation mode
        if self.navigation_mode:

            #ST + BK while under navigation mode
            if self.navigation_stand:
                self.navigation_mode = False
                self.target_mode = STAND
                MMN.NAVIGATION_COMMAND.set({'navigation_mode': np.array([0.0])})
                self.navigation_stand = False

            #under auto navigation mode and get goal pose
            if navigation[0] == 1:
                #excuting
                if navigation_status[0] == 2 or navigation_status[0] == 0:
                # if navigation_status[0] !=4:
                    self.target_mode = WALK
                else:
                    self.target_mode = STAND

                current_mode = MM.LOCOMOTION_REFERENCE.get()
                if current_mode['locomotion_mode'] == STAND:
                    horizontal_velocity = np.array([0, 0])
                    navigation_yaw_rate = np.array([0])

                input_data = {'locomotion_mode':     np.array([self.target_mode]),
                              'horizontal_velocity': horizontal_velocity,
                              'yaw_rate':            navigation_yaw_rate}
            else:
                input_data = {'locomotion_mode': np.array([self.target_mode])}

        #under apf mode controlled by combo UI
        if self.apf_mode:

            self.target_mode = WALK if self.apf_walk else STAND

            if in_aviliable_area[0] == 0:
                input_data = {'locomotion_mode':     np.array([self.target_mode]),
                                  'horizontal_velocity': np.array([self.parameter[COM_VELOCITY_X]['value_filter'], self.parameter[COM_VELOCITY_Y]['value_filter']]),
                                  'yaw_rate':            np.array([self.parameter[BASE_YAW_RATE]['value_filter']]) * DEG2RAD}
            if in_aviliable_area[0] == 1:
                input_data = {'locomotion_mode':     np.array([self.target_mode]),
                                'horizontal_velocity': horizontal_velocity_apf,
                                'yaw_rate':            np.array([self.parameter[BASE_YAW_RATE]['value_filter']]) * DEG2RAD}

        #general mode
        else:
            input_data = {'locomotion_mode':         np.array([self.mode]),
                          'horizontal_velocity':     np.array(COM_VELOCITY_COMPENSATION[WALK]) if self.mode == STAND else np.array([self.parameter[COM_VELOCITY_X]['value_filter'], self.parameter[COM_VELOCITY_Y]['value_filter']]),
                          'yaw_rate':                np.zeros(1) if self.mode == STAND else np.array([self.parameter[BASE_YAW_RATE]['value_filter']]) * DEG2RAD,
                          'com_position_change':     np.array([self.parameter[COM_POSITION_X]['value_filter'], self.parameter[COM_POSITION_Y]['value_filter'], self.parameter[COM_POSITION_Z]['value_filter']]),
                          'base_euler_angle_change': np.array([self.parameter[BASE_ORIENTATION_X]['value_filter'], self.parameter[BASE_ORIENTATION_Y]['value_filter'], self.parameter[BASE_ORIENTATION_Z]['value_filter']]) * DEG2RAD,
                          'right_foot_yaw_change':   np.array([self.parameter[FOOT_YAW_RIGHT]['value_filter']]) * DEG2RAD,
                          'left_foot_yaw_change':    np.array([self.parameter[FOOT_YAW_LEFT]['value_filter']])  * DEG2RAD,
                          'cop_clearance_change':    np.array([self.parameter[FOOT_CLEARANCE_X]['value_filter'], self.parameter[FOOT_CLEARANCE_Y]['value_filter']]),
                          'posture':                 np.array([self.posture_id]),
                          'grip':                    np.array([self.Manipulation_command])}

        MM.USER_COMMAND.set(input_data)

        data = MMM.MANIPULATION_STATUS.get()
        a = MM.LOCOMOTION_REFERENCE.get() 
        b = MM.USER_COMMAND.get()     
        if navigation_status[0] == 4 :
            self.headmove = True
            self.navigation_mode = False
            #self.target_mode = STAND
            MMN.NAVIGATION_COMMAND.set({'navigation_mode': np.array([0.0])})
            self.navigation_stand = False

        # if data['status'] in [6] and self.Manipulation_command==2 : 
        #     print("ssssssssssssssssssssssssssss")
        #     self.Manipulation_command=0

        if (navigation_status[0] == 4 and self.Manipulation_command!=3 and self.Manipulation_command!=4 ) or Themis.gamepad['MANIPULATION']==2:
            self.headmove = True
            if a['locomotion_mode']==STAND:
                # time.sleep(1)
                
                self.Manipulation_command=2
                MMN.NAVIGATION_COMMAND.set({'navigation_status':np.array([0])})

        if Themis.gamepad['MANIPULATION']==3:
            self.Manipulation_command=3
        elif Themis.gamepad['A']:
            print("ssssssssssssssssssssssssssss")
            self.Manipulation_command=4
        # elif Themis.gamepad['ST'] and Themis.gamepad['X']:
        #     print("ssssssssssssssssssssssssssss")
        #     self.Manipulation_command=99
        # elif Themis.gamepad['ST'] and Themis.gamepad['B']:
        #     print("ssssssssssssssssssssssssssss")
        #     self.Manipulation_command=2
        # elif Themis.gamepad['ST'] and Themis.gamepad['U']:
        #     self.Manipulation_command=81
        #     self.posture_start_time = time.perf_counter()
        elif Themis.gamepad['ST'] and Themis.gamepad['D']:
            self.Manipulation_command=82
            self.posture_start_time = time.perf_counter()
        elif Themis.gamepad['ST'] and Themis.gamepad['L']:
            self.Manipulation_command=83
            self.posture_start_time = time.perf_counter()
        elif Themis.gamepad['ST'] and Themis.gamepad['R']:
            self.Manipulation_command=84
            self.posture_start_time = time.perf_counter()
        elif Themis.gamepad['ST'] and Themis.gamepad['RS']:
            self.Manipulation_command=85
            self.posture_start_time = time.perf_counter()
        # elif Themis.gamepad['ST'] and Themis.gamepad['LS']:
        #     self.Manipulation_command=86
        #     self.posture_start_time = time.perf_counter()

        if data['status'] in [5] and (self.Manipulation_command in [0, 2]):
            
            self.Manipulation_command=0
            self.headmove = False

        print("data['status'] ",self.Manipulation_command,data['status'],b['grip'],navigation_status[0],Themis.gamepad['MANIPULATION'] )
  
    def display(self):
        # get BEAR info
        leg_r_data = MM.RIGHT_LEG_BEAR_STATE.get()
        leg_l_data = MM.LEFT_LEG_BEAR_STATE.get()
        arm_r_data = MM.RIGHT_ARM_BEAR_STATE.get()
        arm_l_data = MM.LEFT_ARM_BEAR_STATE.get()
        head_data  = MM.HEAD_BEAR_STATE.get()

        vol_leg_r_msg, vol_leg_l_msg, vol_arm_r_msg, vol_arm_l_msg, vol_head_msg = " ", " ", " ", " ", " "
        tem_leg_r_msg, tem_leg_l_msg, tem_arm_r_msg, tem_arm_l_msg, tem_head_msg = " ", " ", " ", " ", " "
        for idx in range(6):
            vol_leg_r_i = leg_r_data['bear_voltages'][idx]
            vol_leg_r_msg += (colored(str(vol_leg_r_i)[0:4], 'red') if vol_leg_r_i < 24 else str(vol_leg_r_i)[0:4]) + " "

            vol_leg_l_i = leg_l_data['bear_voltages'][idx]
            vol_leg_l_msg += (colored(str(vol_leg_l_i)[0:4], 'red') if vol_leg_l_i < 24 else str(vol_leg_l_i)[0:4]) + " "

            tem_leg_r_i = leg_r_data['bear_temperatures'][idx]
            tem_leg_r_msg += (colored(str(tem_leg_r_i)[0:4], 'red') if vol_leg_r_i > 75 else str(tem_leg_r_i)[0:4]) + " "

            tem_leg_l_i = leg_l_data['bear_temperatures'][idx]
            tem_leg_l_msg += (colored(str(tem_leg_l_i)[0:4], 'red') if tem_leg_l_i > 75 else str(tem_leg_l_i)[0:4]) + " "

        for idx in range(6):
            vol_arm_r_i = arm_r_data['bear_voltages'][idx]
            vol_arm_r_msg += (colored(str(vol_arm_r_i)[0:4], 'red') if vol_arm_r_i < 24 else str(vol_arm_r_i)[0:4]) + " "

            vol_arm_l_i = arm_l_data['bear_voltages'][idx]
            vol_arm_l_msg += (colored(str(vol_arm_l_i)[0:4], 'red') if vol_arm_l_i < 24 else str(vol_arm_l_i)[0:4]) + " "

            tem_arm_r_i = arm_r_data['bear_temperatures'][idx]
            tem_arm_r_msg += (colored(str(tem_arm_r_i)[0:4], 'red') if tem_arm_r_i > 75 else str(tem_arm_r_i)[0:4]) + " "

            tem_arm_l_i = arm_l_data['bear_temperatures'][idx]
            tem_arm_l_msg += (colored(str(tem_arm_l_i)[0:4], 'red') if tem_arm_l_i > 75 else str(tem_arm_l_i)[0:4]) + " "

        for idx in range(2):
            vol_head_i = head_data['bear_voltages'][idx]
            vol_head_msg += (colored(str(vol_head_i)[0:4], 'red') if vol_head_i < 24 else str(vol_head_i)[0:4]) + " "

            tem_head_i = head_data['bear_temperatures'][idx]
            tem_head_msg += (colored(str(tem_head_i)[0:4], 'red') if tem_head_i > 75 else str(tem_head_i)[0:4]) + " "

        os.system('clear')
        print("====== The User Input Thread is running at", loop_freq, "Hz... ======")
        print()
        print("BEAR Voltage [V]:     ", vol_leg_r_msg, vol_leg_l_msg)
        print("                      ", vol_arm_r_msg, vol_arm_l_msg)
        print("                      ", vol_head_msg)
        print("BEAR Temperature [°C]:", tem_leg_r_msg, tem_leg_l_msg)
        print("                      ", tem_arm_r_msg, tem_arm_l_msg)
        print("                      ", tem_head_msg)
        print("_________")
        print()
        print("IN", self.mode_name[self.mode], "(press SPACEBAR + 0/1/2 to balance/walk/run)")
        print("_________")
        print()
        if self.mode == STAND:
            print("Body Orientation")
            print("-      roll (T/Y):",  self.float2str(self.parameter[BASE_ORIENTATION_X]['value'], 'ang'), "[deg]")
            print("-     pitch (U/I):",  self.float2str(self.parameter[BASE_ORIENTATION_Y]['value'], 'ang'), "[deg]")
            print("-       yaw (O/P):",  self.float2str(self.parameter[BASE_ORIENTATION_Z]['value'], 'ang'), "[deg]")
            print()
            print("CoM Position")
            print("-  sagittal (F/G):",  self.float2str(self.parameter[COM_POSITION_X]['value'], 'len'), "[cm]")
            print("-   lateral (H/J):",  self.float2str(self.parameter[COM_POSITION_Y]['value'], 'len'), "[cm]")
            print("-  vertical (K/L):",  self.float2str(self.parameter[COM_POSITION_Z]['value'], 'len'), "[cm]")
        elif self.mode == WALK:
            print("CoM Velocity")
            print("-   sagittal (W/S):", self.float2str(self.parameter[COM_VELOCITY_X]['value'], 'len'), "[cm/s]")
            print("-    lateral (A/D):", self.float2str(self.parameter[COM_VELOCITY_Y]['value'], 'len'), "[cm/s]")
            print("-        yaw (Q/E):", self.float2str(self.parameter[BASE_YAW_RATE]['value'],  'ang'), "[deg/s]")
            print()
            print("Swing Foot")
            print("-  right yaw (Z/X):", self.float2str(self.parameter[FOOT_YAW_RIGHT]['value'],   'ang'), "[deg]")
            print("-   left yaw (C/V):", self.float2str(self.parameter[FOOT_YAW_LEFT]['value'],    'ang'), "[deg]")
            print("- foot clr x (N/M):", self.float2str(self.parameter[FOOT_CLEARANCE_X]['value'], 'len'), "[cm]")
            print("- foot clr y (</>):", self.float2str(self.parameter[FOOT_CLEARANCE_Y]['value'], 'len'), "[cm]")
        print()
        print("Press R to recover.")
        if self.screen_flag:
            cprint("Press Ctrl+A+D to go back to the terminal.", 'yellow')

    @staticmethod
    def axis2value(x, x_max, x_min):
        n = 1
        if x > 0:
            val = x**n * x_max
        else:
            val = (-x)**n * x_min
        return val

    @staticmethod
    def float2str(f, t='default'):
        if t == 'len':
            f = round(f * 1000) / 10
        else:
            f = round(f * 100) / 100

        if f >= 100:
            s = '+' + str(f)[:-1]
        elif f >= 10:
            s = '+' + str(f)
        elif 0 < f < 10:
            s = '+' + str(f) + '0'
        elif f == 0:
            s = ' ' + str(f) + '0'
        elif -10 < f < 0:
            s = str(f) + '0'
        else:
            s = str(f)

        return s


def main_loop():
    check_thread_frequency = 10
    check_thread_duration  = 1. / check_thread_frequency

    last_check_thread_time = time.perf_counter()

    thread_check = False

    t0 = time.perf_counter()
    try:
        while True:
            # time info
            loop_start_time = time.perf_counter()

            # check threading issue
            last_check_thread_elapse = loop_start_time - last_check_thread_time
            if last_check_thread_elapse > check_thread_duration:
                last_check_thread_time = loop_start_time
                if Themis.thread_issue(thread_name='command'):
                    Themis.stop_threading()

            if not thread_check and loop_start_time - t0 > 1:
                MM.THREAD_STATE.set({'command': np.array([1])}, opt='update')  # thread is running
                thread_check = True

            # update user command
            uc.update()

            # check time to ensure the thread stays at a consistent running loop
            loop_elapsed_time = time.perf_counter() - loop_start_time
            if loop_elapsed_time > loop_duration * 1.5:
                cprint("Delayed " + str(1e3 * (loop_elapsed_time - loop_duration))[0:5] + " ms", 'yellow')
            elif loop_elapsed_time < loop_duration:
                # if HARDWARE:
                #     time.sleep(max(0, loop_duration - loop_elapsed_time - 5e-5))
                # else:
                #     while Themis.get_time() - loop_start_time < loop_duration:
                #         time.sleep(0.00005)

                Themis.delay_time(loop_duration - loop_elapsed_time, sim=False)
    finally:
        uc.terminate()


if __name__ == '__main__':
    # Themis Setup
    Themis = RDS.RobotDataManager()

    # Control Frequency
    loop_freq     = 20  # run     at 20 Hz
    display_freq  = 10  # display at 10 Hz
    loop_duration = 1 / loop_freq

    # User Command Input Setup
    ctrl = 'gamepad' if GAMEPAD else 'keyboard'
    uc = UserCommand(robot=Themis, controller=ctrl, display_frequency=display_freq)

    try:
        main_loop()
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({'command': np.array([0])}, opt='update')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'command': np.array([2])}, opt='update')  # thread in error
    finally:
        uc.terminate()