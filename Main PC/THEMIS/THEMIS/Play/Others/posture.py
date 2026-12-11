#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "December 18, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script for setting posture of THEMIS, e.g., arm & head movement
'''

import lcm
import time
import traceback
import numpy as np
import Setting.robot_data as RDS
import Startup.memory_manager as MM
from Play.config import *
from termcolor import cprint
from Setting.Macros.model_macros import *
from Play.Others.action_commands_t import *
from Play.Manipulation.manipulation_macros import *
# from Test.Actuator.set_joint import set_goal_joint_positions


def set_goal_joint_positions(robot, npt, dt,
                             right_arm_goal_positions=None,
                             left_arm_goal_positions=None,
                             head_goal_positions=None,
                             right_hand_goal_positions=None,
                             left_hand_goal_positions=None,
                             right_arm_initial_positions=None,
                             left_arm_initial_positions=None,
                             head_initial_positions=None,
                             right_hand_initial_positions=None,
                             left_hand_initial_positions=None):
    
    joint_id_list = []
    chain_id_list = []
    traj_list = defaultdict(int)

    if right_arm_goal_positions is not None:
        # joint_id_list += ARM_R_JOINT_ID_LIST
        # chain_id_list += [CHAIN_ARM_R]
        robot.update_joint_states(chains=[CHAIN_ARM_R])
        if right_arm_initial_positions is not None:
            for idx, joint_id in enumerate(ARM_R_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(right_arm_initial_positions[idx], right_arm_goal_positions[idx], npt, endpoint=True)
        else:
            for idx, joint_id in enumerate(ARM_R_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(robot.joint_position[joint_id], right_arm_goal_positions[idx], npt, endpoint=True)

    if left_arm_goal_positions is not None:
        # joint_id_list += ARM_L_JOINT_ID_LIST
        # chain_id_list += [CHAIN_ARM_L]
        robot.update_joint_states(chains=[CHAIN_ARM_L])
        if left_arm_initial_positions is not None:
            for idx, joint_id in enumerate(ARM_L_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(left_arm_initial_positions[idx], left_arm_goal_positions[idx], npt, endpoint=True)
        else:
            for idx, joint_id in enumerate(ARM_L_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(robot.joint_position[joint_id], left_arm_goal_positions[idx], npt, endpoint=True)

    if head_goal_positions is not None:
        joint_id_list += HEAD_JOINT_ID_LIST
        chain_id_list += [CHAIN_HEAD]
        robot.update_joint_states(chains=[CHAIN_HEAD])
        if head_initial_positions is not None:
            for idx, joint_id in enumerate(HEAD_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(head_initial_positions[idx], head_goal_positions[idx], npt, endpoint=True)
        else:
            for idx, joint_id in enumerate(HEAD_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(robot.joint_position[joint_id], head_goal_positions[idx], npt, endpoint=True)

    if right_hand_goal_positions is not None:
        joint_id_list += HAND_R_JOINT_ID_LIST
        chain_id_list += [CHAIN_HAND_R]
        robot.update_joint_states(chains=[CHAIN_HAND_R])
        if right_hand_initial_positions is not None:
            for idx, joint_id in enumerate(HAND_R_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(right_hand_initial_positions[idx], right_hand_goal_positions[idx], npt, endpoint=True)
        else:
            for idx, joint_id in enumerate(HAND_R_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(robot.joint_position[joint_id], right_hand_goal_positions[idx], npt, endpoint=True)

    if left_hand_goal_positions is not None:
        joint_id_list += HAND_L_JOINT_ID_LIST
        chain_id_list += [CHAIN_HAND_L]
        robot.update_joint_states(chains=[CHAIN_HAND_L])
        if left_hand_initial_positions is not None:
            for idx, joint_id in enumerate(HAND_L_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(left_hand_initial_positions[idx], left_hand_goal_positions[idx], npt, endpoint=True)
        else:
            for idx, joint_id in enumerate(HAND_L_JOINT_ID_LIST):
                traj_list[joint_id] = np.linspace(robot.joint_position[joint_id], left_hand_goal_positions[idx], npt, endpoint=True)

    for tdx in range(npt):
        for joint_id in joint_id_list:
            robot.goal_joint_position[joint_id] = traj_list[joint_id][tdx]
        robot.set_joint_positions(chains=chain_id_list)

        if right_arm_goal_positions is not None and left_arm_goal_positions is not None:
            manipulation_reference_data = {'right_manipulation_mode':  np.array([POSE]),
                                           'right_manipulation_phase': np.array([SWING]),
                                           'right_arm_pose':           np.array([traj_list[joint_id][tdx] for joint_id in ARM_R_JOINT_ID_LIST]),
                                           
                                           'left_manipulation_mode':   np.array([POSE]),
                                           'left_manipulation_phase':  np.array([SWING]),
                                           'left_arm_pose':            np.array([traj_list[joint_id][tdx] for joint_id in ARM_L_JOINT_ID_LIST])}
        elif right_arm_goal_positions is not None:
            manipulation_reference_data = {'right_manipulation_mode':  np.array([POSE]),
                                           'right_manipulation_phase': np.array([SWING]),
                                           'right_arm_pose':           np.array([traj_list[joint_id][tdx] for joint_id in ARM_R_JOINT_ID_LIST])}
        elif left_arm_goal_positions is not None:
            manipulation_reference_data = {'left_manipulation_mode':  np.array([POSE]),
                                           'left_manipulation_phase': np.array([SWING]),
                                           'left_arm_pose':           np.array([traj_list[joint_id][tdx] for joint_id in ARM_L_JOINT_ID_LIST])}
        else:
            manipulation_reference_data = {}
        MM.MANIPULATION_REFERENCE.set(manipulation_reference_data, opt='update')
        
        # time.sleep(dt)
        robot.delay_time(dt)


def main_loop():
    # lcm setup
    lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=1")
    msg = action_commands_t()

    Themis = RDS.RobotDataManager()

    # q0_arm_r = np.array([-0.10, +1.40, +1.57, +0.40, 0.00, 0.00, -1.50])
    # q0_arm_l = np.array([-0.10, -1.40, -1.57, -0.40, 0.00, 0.00, +1.50])
    q0_arm_r = np.array(NOMINAL_ARM_POSE[IDLE][RIGHT])
    q0_arm_l = np.array(NOMINAL_ARM_POSE[IDLE][LEFT])
    q0_head  = np.array([ 0.00,  0.00])
    q0_hand_r = np.array([2.00, 1.80, 2.00, 1.80, +0.40, 1.80, 3.00])
    q0_hand_l = np.array([2.00, 1.80, 2.00, 1.80, +0.40, 1.80, 3.00])

    Td = 0.01 if HARDWARE else 0.02

    print("====== THEMIS Posture Thread is running ... ======")

    t0 = Themis.get_time()
    thread_check = False
    while True:
        loop_start_time = Themis.get_time() - t0

        # check threading issue
        if Themis.thread_issue():
            Themis.stop_threading()

        if loop_start_time > 1 and not thread_check:
            cprint("THREAD IS DOING GREAT!", 'green')
            MM.THREAD_STATE.set({'posture': np.array([1])}, opt='update')  # thread is running
            thread_check = True

        Themis.update_command_states()

        msg.command_code = int(Themis.cmd_posture)
        print(Themis.cmd_posture)

        if Themis.cmd_posture == 0:  # initial
            Ns = 200
            set_goal_joint_positions(Themis, Ns, Td,
                                     right_arm_goal_positions=q0_arm_r,
                                     left_arm_goal_positions=q0_arm_l,
                                     right_hand_goal_positions=q0_hand_r,
                                     left_hand_goal_positions=q0_hand_l)
        elif Themis.cmd_posture in [11, 12]:  # hello_self_intro
            msg.utime = 2000
            lc.publish("POSTURE", msg.encode())

            # Ns = 200
            # q1_arm_r = np.array([0.75, +1.20, +1.42, +2.47, 0.00, -1.25, -2.50])
            # q1_hand_r = np.array([0, 0, 0, 0, 0, 0, 3.0])
            # set_goal_joint_positions(Themis, Ns, Td,
            #                              right_arm_goal_positions=q1_arm_r,
            #                              right_hand_goal_positions=q1_hand_r)
            # for _ in range(2):
            #     Ns = 50
            #     q2_arm_r = np.array([0.75, +1.20, +1.42, +2.47, 0.00, -1.25, -2.00])
            #     set_goal_joint_positions(Themis, Ns, Td,
            #                                  right_arm_goal_positions=q2_arm_r,
            #                                  right_arm_initial_positions=q1_arm_r)
            #     Ns = 50
            #     set_goal_joint_positions(Themis, Ns, Td,
            #                                  right_arm_goal_positions=q1_arm_r,
            #                                  right_arm_initial_positions=q2_arm_r)
                
            # Ns = 200
            # set_goal_joint_positions(Themis, Ns, Td,
            #                              right_arm_goal_positions=q0_arm_r,
            #                              right_hand_goal_positions=q0_hand_r,
            #                              right_arm_initial_positions=q1_arm_r)
            
            Ns = 200
            q1_arm_l = np.array([0.75, -1.20, -1.42, -2.47, 0.00, +1.25, +2.50])
            q1_hand_l = np.array([0, 0, 0, 0, -1.6, 0, 3.0])
            set_goal_joint_positions(Themis, Ns, Td,
                                     left_arm_goal_positions=q1_arm_l,
                                     left_hand_goal_positions=q1_hand_l)
            for _ in range(2):
                Ns = 50
                q2_arm_l = np.array([0.75, -1.20, -1.42, -2.47, 0.00, +1.25, +2.00])
                set_goal_joint_positions(Themis, Ns, Td,
                                         left_arm_goal_positions=q2_arm_l,
                                         left_arm_initial_positions=q1_arm_l)
                Ns = 50
                set_goal_joint_positions(Themis, Ns, Td,
                                         left_arm_goal_positions=q1_arm_l,
                                         left_arm_initial_positions=q2_arm_l
                                         )
            
            Ns = 200
            set_goal_joint_positions(Themis, Ns, Td,
                                     left_arm_goal_positions=q0_arm_l,
                                     left_hand_goal_positions=q0_hand_l,
                                     left_arm_initial_positions=q1_arm_l)
        # elif Themis.cmd_posture == 13:  # roboto
        #     msg.utime = 500
        #     lc.publish("POSTURE", msg.encode())

        #     time.sleep(2)
        # elif Themis.cmd_posture == 14:  # bye
        #     msg.utime = 2000
        #     lc.publish("POSTURE", msg.encode())
        
        #     # Ns = 200
        #     # q1_arm_r = np.array([1.50, 0.95, 1.47, 2.05, 0.00, -1.50, -2.50])
        #     # q1_hand_r = np.array([0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 3.00])
        #     # set_goal_joint_positions(Themis, Ns, Td,
        #     #                              right_arm_goal_positions=q1_arm_r,
        #     #                              right_hand_goal_positions=q1_hand_r)
        #     # for _ in range(1):
        #     #     Ns = 75
        #     #     q2_arm_r = np.array([1.50, 1.45, 0.97, 2.05, 0.00, -1.50, -2.50])
        #     #     set_goal_joint_positions(Themis, Ns, Td,
        #     #                                  right_arm_goal_positions=q2_arm_r,
        #     #                                  right_arm_initial_positions=q1_arm_r)
        #     #     Ns = 75
        #     #     set_goal_joint_positions(Themis, Ns, Td,
        #     #                                  right_arm_goal_positions=q1_arm_r,
        #     #                                  right_arm_initial_positions=q2_arm_r)
        #     # Ns = 200
        #     # set_goal_joint_positions(Themis, Ns, Td,
        #     #                              right_arm_goal_positions=q0_arm_r,
        #     #                              right_hand_goal_positions=q0_hand_r,
        #     #                              right_arm_initial_positions=q1_arm_r)

        #     Ns = 200
        #     q1_arm_l = np.array([1.50, -0.95, -1.47, -2.05, 0.00, 1.50, +2.50])
        #     q1_hand_l = np.array([0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 3.00])
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                                  left_arm_goal_positions=q1_arm_l,
        #                                  left_hand_goal_positions=q1_hand_l)
        #     for _ in range(2):
        #         Ns = 75
        #         q2_arm_l = np.array([1.50, -1.45, -0.97, -2.05, 0.00, +1.50, +2.50])
        #         set_goal_joint_positions(Themis, Ns, Td,
        #                                      left_arm_goal_positions=q2_arm_l,
        #                                      left_arm_initial_positions=q1_arm_l
        #                                      )
        #         Ns = 75
        #         set_goal_joint_positions(Themis, Ns, Td,
        #                                      left_arm_goal_positions=q1_arm_l,
        #                                      left_arm_initial_positions=q2_arm_l
        #                                      )
        #     Ns = 200
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                                  left_arm_goal_positions=q0_arm_l,
        #                                  left_hand_goal_positions=q0_hand_l,
        #                                  left_arm_initial_positions=q1_arm_l)
        # elif Themis.cmd_posture == 15:  # reply
        #     msg.utime = 500
        #     lc.publish("POSTURE", msg.encode())

        #     Ns = 50
        #     q1_head  = np.array([0.0, -0.2])
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                              head_goal_positions=q1_head)
            
        #     Ns = 50
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                              head_goal_positions=q0_head,
        #                              head_initial_positions=q1_head)
        # elif Themis.cmd_posture == 16:  # enjoy
        #     msg.utime = 500
        #     lc.publish("POSTURE", msg.encode())

        #     # Ns = 100
        #     # q1_arm_r = np.array([-0.10, +1.40, +1.50, +1.50, 0.00, 0.00, 0.00])
        #     # q1_hand_r = np.array([1.5, 0., 1.5, 0., 1.5, 0.0, 3.0,])
        #     # set_goal_joint_positions(Themis, Ns, Td,
        #     #                              right_arm_goal_positions=q1_arm_r,
        #     #                              right_hand_goal_positions=q1_hand_r)
        #     # time.sleep(1)
        #     # set_goal_joint_positions(Themis, Ns, Td,
        #     #                              right_arm_goal_positions=q0_arm_r,
        #     #                              right_hand_goal_positions=q0_hand_r,
        #     #                              right_arm_initial_positions=q1_arm_r)

        #     Ns = 100
        #     q1_arm_l = np.array([-0.10, -1.40, -1.50, -1.50, 0.00, 0.00, 0.00])
        #     q1_hand_l = np.array([1.5, 0., 1.5, 0., 1.5, 0.0, 3.0,])
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                                  left_arm_goal_positions=q1_arm_l,
        #                                  left_hand_goal_positions=q1_hand_l)
        #     time.sleep(1)
        #     set_goal_joint_positions(Themis, Ns, Td,
        #                                  left_arm_goal_positions=q0_arm_l,
        #                                  left_hand_goal_positions=q0_hand_l,
        #                                  left_arm_initial_positions=q1_arm_l)
        # elif Themis.cmd_posture == 17:  # my bad
        #     msg.utime = 500
        #     lc.publish("POSTURE", msg.encode())

        #     time.sleep(2)

        # elif Themis.cmd_posture == 18:  # long intro
        #     msg.utime = 500
        #     lc.publish("POSTURE", msg.encode())

        #     t0 = Themis.get_time()
        #     while True:
        #         t = Themis.get_time() - t0

        #         if t < 0.5:
        #             # Hello everyone ... Westwood Robotics
        #             # Ns = 200
        #             # q1_arm_r = np.array([0.75, +1.20, +1.42, +2.47, 0.00, -1.25, -2.50])
        #             # q1_hand_r = np.array([0, 0, 0, 0, 0, 0, 3.0])
        #             # set_goal_joint_positions(Themis, Ns, Td,
        #             #                              right_arm_goal_positions=q1_arm_r,
        #             #                              right_hand_goal_positions=q1_hand_r)
        #             # for _ in range(2):
        #             #     Ns = 50
        #             #     q2_arm_r = np.array([0.75, +1.20, +1.42, +2.47, 0.00, -1.25, -2.00])
        #             #     set_goal_joint_positions(Themis, Ns, Td,
        #             #                                  right_arm_goal_positions=q2_arm_r,
        #             #                                  right_arm_initial_positions=q1_arm_r)
        #             #     Ns = 50
        #             #     set_goal_joint_positions(Themis, Ns, Td,
        #             #                                  right_arm_goal_positions=q1_arm_r,
        #             #                                  right_arm_initial_positions=q2_arm_r)
                        
        #             # Ns = 200
        #             # set_goal_joint_positions(Themis, Ns, Td,
        #             #                              right_arm_goal_positions=q0_arm_r,
        #             #                              right_hand_goal_positions=q0_hand_r,
        #             #                              right_arm_initial_positions=q1_arm_r)
                    
        #             Ns = 200
        #             q1_arm_l = np.array([0.75, -1.20, -1.42, -2.47, 0.00, +1.25, +2.50])
        #             q1_hand_l = np.array([0, 0, 0, 0, 0, 0, 3.0])
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         left_arm_goal_positions=q1_arm_l,
        #                                         left_hand_goal_positions=q1_hand_l)
        #             for _ in range(2):
        #                 Ns = 50
        #                 q2_arm_l = np.array([0.75, -1.20, -1.42, -2.47, 0.00, +1.25, +2.00])
        #                 set_goal_joint_positions(Themis, Ns, Td,
        #                                             left_arm_goal_positions=q2_arm_l,
        #                                             left_arm_initial_positions=q1_arm_l
        #                                             )
        #                 Ns = 50
        #                 set_goal_joint_positions(Themis, Ns, Td,
        #                                             left_arm_goal_positions=q1_arm_l,
        #                                             left_arm_initial_positions=q2_arm_l
        #                                             )
                    
        #             Ns = 200
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         left_arm_goal_positions=q0_arm_l,
        #                                         left_hand_goal_positions=q0_hand_l,
        #                                         left_arm_initial_positions=q1_arm_l)
        #         elif 6.5 < t < 7:
        #             # As you ... control software
        #             q1_arm_r = np.array([-0.10, +1.40, +2.00, +1.50, 0.00, +0.00, -0.00])
        #             q1_arm_l = np.array([-0.10, -1.40, -2.00, -1.50, 0.00, +0.00, +0.00])
        #             q1_hand_r = np.array([+1.00, +0.50, +1.00, +0.50, +1.00, +0.50, +3.00])
        #             q1_hand_l = np.array([+1.00, +0.50, +1.00, +0.50, +1.00, +0.50, +3.00])
        #             Ns = 200
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                          right_arm_goal_positions=q1_arm_r,
        #                                          left_arm_goal_positions=q1_arm_l,
        #                                          right_hand_goal_positions=q1_hand_r,
        #                                          left_hand_goal_positions=q1_hand_l)
                    
        #             time.sleep(3)
                    
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                          right_arm_goal_positions=q0_arm_r,
        #                                          left_arm_goal_positions=q0_arm_l,
        #                                          head_goal_positions=q0_head,
        #                                          right_hand_goal_positions=q0_hand_r,
        #                                          left_hand_goal_positions=q0_hand_l
        #                                          )
                
        #         elif 12 < t < 12.5:
        #             # I have ... force control
        #             q1_arm_r = np.array([-0.10, +1.40, +1.50, +1.50, 0.00, +0.00, -2.80])
        #             q1_arm_l = np.array([-0.10, -1.40, -1.50, -1.50, 0.00, +0.00, +2.80])
        #             Ns = 200
        #             # set_goal_joint_positions(Themis, Ns, Td,
        #             #                             right_arm_goal_positions=q1_arm_r,
        #             #                             left_arm_goal_positions=q1_arm_l)
                    
        #             # time.sleep(1)

        #         elif 21 < t < 21.5:
        #             # My end-effectors ... delicate tasks
        #             # watch hands
        #             Ns = 200
        #             q1_head  = np.array([0.0, -0.4])
        #             q1_arm_r = np.array([+0.50, +1.40, +1.30, +1.60, 0.00, +1.20, -1.50])
        #             q1_arm_l = np.array([+0.50, -1.40, -1.30, -1.60, 0.00, -1.20, +1.50])
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         head_goal_positions=q1_head,
        #                                         right_arm_goal_positions=q1_arm_r,
        #                                         left_arm_goal_positions=q1_arm_l)

        #             # move fingers
        #             Ns = 100
        #             q1_hand_r = np.array([+0.00, +1.50, +0.00, +1.50, +0.00, +1.50, +3.00])
        #             q1_hand_l = np.array([+0.00, +1.50, +0.00, +1.50, +0.00, +1.50, +0.50])
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_hand_goal_positions=q1_hand_r,
        #                                         left_hand_goal_positions=q1_hand_l
        #                                         )
                    
        #             Ns = 100
        #             q2_hand_r = np.array([+0.00, +1.50, +0.00, +1.50, +0.00, +1.50, +1.50])
        #             q2_hand_l = np.array([+0.80, +0.80, +0.80, +0.80, +0.80, +0.80, +0.50])
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_hand_goal_positions=q2_hand_r,
        #                                         left_hand_goal_positions=q2_hand_l
        #                                         )
                    
        #             Ns = 100
        #             q3_hand_r = np.array([+0.00, +1.50, +0.00, +1.50, +0.00, +1.50, +0.00])
        #             q3_hand_l = np.array(q1_hand_l)
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_hand_goal_positions=q3_hand_r,
        #                                         left_hand_goal_positions=q3_hand_l
        #                                         )
                    
        #             Ns = 100
        #             q4_hand_r = np.array([+0.00, +1.50, +0.00, +1.50, +0.00, +1.50, +1.50])
        #             q4_hand_l = np.array(q2_hand_l)
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_hand_goal_positions=q4_hand_r,
        #                                         left_hand_goal_positions=q4_hand_l
        #                                         )
                    
        #             Ns = 100
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_hand_goal_positions=q0_hand_r,
        #                                         left_hand_goal_positions=q0_hand_l
        #                                         )

        #             time.sleep(1)
                    
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_arm_goal_positions=q0_arm_r,
        #                                         left_arm_goal_positions=q0_arm_l,
        #                                         head_goal_positions=q0_head,
        #                                         right_hand_goal_positions=q0_hand_r,
        #                                         left_hand_goal_positions=q0_hand_l
        #                                         )

        #         elif 31 < t < 31.5:
        #             # I see ... them safely
        #             Ns = 200
        #             q1_arm_r = np.array([+0.80, +1.25, +1.16, +2.19, 0.00, +0.53, -2.42])
        #             q1_arm_l = np.array([+0.39, -0.89, -0.51, -2.10, 0.00, -0.60, +1.58])
        #             q1_hand_r = np.array([+1.94, +0.28, +1.75, +1.75, +2.17, +1.70, +3.06])
        #             q1_hand_l = np.array([+2.06, +2.00, +2.04, +0.71, +2.13, +1.78, +3.07])
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_arm_goal_positions=q1_arm_r,
        #                                         left_arm_goal_positions=q1_arm_l,
        #                                         right_hand_goal_positions=q1_hand_r,
        #                                         left_hand_goal_positions=q1_hand_l
        #                                         )
                    
        #             # Ns = 100
        #             # q1_head = np.array([-1.1, +0.2])
        #             # set_goal_joint_positions(The  mis, Ns, Td,
        #             #                              head_goal_positions=q1_head
        #             #                              )

        #             time.sleep(3)
                    
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_arm_goal_positions=q0_arm_r,
        #                                         left_arm_goal_positions=q0_arm_l,
        #                                         head_goal_positions=q0_head,
        #                                         right_hand_goal_positions=q0_hand_r,
        #                                         left_hand_goal_positions=q0_hand_l
        #                                         )

        #         elif 45 < t < 45.5:
        #             # Whether you're ... success together!
        #             q1_arm_r = np.array([-0.10, +1.40, +2.00, +1.50, 0.00, +0.00, -0.00])
        #             q1_arm_l = np.array([-0.10, -1.40, -2.00, -1.50, 0.00, +0.00, +0.00])
        #             q1_hand_r = np.array([+1.00, +0.50, +1.00, +0.50, +1.00, +0.50, +3.00])
        #             q1_hand_l = np.array([+1.00, +0.50, +1.00, +0.50, +1.00, +0.50, +3.00])
        #             Ns = 200
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_arm_goal_positions=q1_arm_r,
        #                                         left_arm_goal_positions=q1_arm_l,
        #                                         right_hand_goal_positions=q1_hand_r,
        #                                         left_hand_goal_positions=q1_hand_l)
                    
        #             time.sleep(3)
                    
        #             set_goal_joint_positions(Themis, Ns, Td,
        #                                         right_arm_goal_positions=q0_arm_r,
        #                                         left_arm_goal_positions=q0_arm_l,
        #                                         head_goal_positions=q0_head,
        #                                         right_hand_goal_positions=q0_hand_r,
        #                                         left_hand_goal_positions=q0_hand_l
        #                                         )
        #         elif t > 53:
        #             break
                    
        time.sleep(0.1)


if __name__ == '__main__':
    # run
    # main_loop()
    try:
        main_loop()
    except RDS.THREAD_STOP:
        cprint("THREAD STOPPED PEACEFULLY!", 'light_grey')
        MM.THREAD_STATE.set({'posture': np.array([0])}, opt='only')  # thread is stopped
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'posture': np.array([2])}, opt='only')  # thread in error