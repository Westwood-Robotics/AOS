#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

import numpy as np
from scipy.spatial.transform import Rotation as R

import Startup.memory_manager as mm
import Play.Navigation.memory_manager as mmn
import Play.Manipulation.memory_manager as mmm
from themis_state_msgs.msg import (
    BatteryState,
    BearTemperature,
    ThreadState,
    BaseState,
    THJointState,
    JointArray,
    BearState,
    BearArray,
    LocomotionPlan,
    FootPrintArray,
    FootArray,
    Foot
)

from std_msgs.msg import String
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Point


class SharedMemoryPublisher(Node):

    def __init__(self):

        super().__init__('shared_memory_publisher')

        # ======================================================
        # Publishers
        # ======================================================

        self.battery_pub = self.create_publisher(
            BatteryState,
            '/themis_battery',
            10
        )

        self.bear_temp_pub = self.create_publisher(
            BearTemperature,
            '/bear_temperature',
            10
        )

        self.thread_state_pub = self.create_publisher(
            ThreadState,
            '/thread_state',
            10
        )

        self.base_state_pub = self.create_publisher(
            BaseState,
            '/base_state',
            10
        )

        self.walk_state_pub = self.create_publisher(
            String,
            '/walk_state',
            10
        )

        self.under_mode_pub = self.create_publisher(
            String,
            '/under_mode',
            10
        )

        self.thjoint_state_pub = self.create_publisher(
            THJointState,
            '/th_joint_state',
            10
        )

        self.bear_state_pub = self.create_publisher(
            BearState,
            '/bear_state',
            10
        )

        self.foot_print_pub = self.create_publisher(
            FootPrintArray,
            '/foot_print',
            10
        )

        self.locomotion_plan_pub = self.create_publisher(
            LocomotionPlan,
            '/locomotion_plan',
            10
        )

        self.joint_state_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.base_imu_pub = self.create_publisher(
            Imu,
            '/base_imu',
            10
        )

        # ======================================================
        # Joint Names
        # ======================================================

        self.head_joint_names = [
            'HEAD_YAW',
            'HEAD_PITCH'
        ]

        self.left_arm_joint_names = [
            'SHOULDER_PITCH_L',
            'SHOULDER_ROLL_L',
            'SHOULDER_YAW_L',
            'ELBOW_PITCH_L',
            'ELBOW_YAW_L',
            'WRIST_PITCH_L',
            'WRIST_YAW_L'
        ]

        self.right_arm_joint_names = [
            'SHOULDER_PITCH_R',
            'SHOULDER_ROLL_R',
            'SHOULDER_YAW_R',
            'ELBOW_PITCH_R',
            'ELBOW_YAW_R',
            'WRIST_PITCH_R',
            'WRIST_YAW_R'
        ]

        self.left_leg_joint_names = [
            'HIP_YAW_L',
            'HIP_ROLL_L',
            'HIP_PITCH_L',
            'KNEE_PITCH_L',
            'ANKLE_PITCH_L',
            'ANKLE_ROLL_L'
        ]

        self.right_leg_joint_names = [
            'HIP_YAW_R',
            'HIP_ROLL_R',
            'HIP_PITCH_R',
            'KNEE_PITCH_R',
            'ANKLE_PITCH_R',
            'ANKLE_ROLL_R'
        ]

        self.left_hand_joint_names = [
            'INDEX_MCP_PITCH_L',
            'INDEX_PIP_PITCH_L',
            'MIDDLE_MCP_PITCH_L',
            'MIDDLE_PIP_PITCH_L',
            'THUMB_MCP_PITCH_L',
            'THUMB_PIP_PITCH_L',
            'PALM_AXIAL_L'
        ]

        self.right_hand_joint_names = [
            'INDEX_MCP_PITCH_R',
            'INDEX_PIP_PITCH_R',
            'MIDDLE_MCP_PITCH_R',
            'MIDDLE_PIP_PITCH_R',
            'THUMB_MCP_PITCH_R',
            'THUMB_PIP_PITCH_R',
            'PALM_AXIAL_R'
        ]

        self.all_joint_names = (
            self.head_joint_names +
            self.left_arm_joint_names +
            self.right_arm_joint_names +
            self.left_leg_joint_names +
            self.right_leg_joint_names +
            self.left_hand_joint_names +
            self.right_hand_joint_names
        )

        # ======================================================
        # Reusable matrices
        # ======================================================

        self._m44 = np.eye(4, dtype=np.float64)

        # ======================================================
        # Preallocated msgs
        # ======================================================

        self.imu_msg = Imu()
        self.base_msg = BaseState()
        self.joint_msg = JointState()

        self.joint_msg.name = self.all_joint_names

        # ======================================================
        # Timer
        # ======================================================

        self.counter = 0

        # 10Hz
        self.timer = self.create_timer(
            0.1,
            self.main_loop
        )

        self.timer = self.create_timer(
            0.01,
            self.imu_loop
        )


        self.get_logger().info(
            "Optimized SharedMemoryPublisher started."
        )

    # ==========================================================
    # MAIN LOOP
    # ==========================================================

    def main_loop(self):

        self.counter += 1

        try:

            self.update_high_freq_tasks()

            if self.counter % 4 == 0:
                self.update_mid_freq_tasks()

            if self.counter % 10 == 0:
                self.update_low_freq_tasks()

            if self.counter >= 20:
                self.counter = 0

        except Exception as e:

            self.get_logger().error(
                f"Loop error: {str(e)}"
            )

    def imu_loop(self):
        try:
            sense_data = mm.SENSE_STATE.get()
            self.publish_imu(sense_data)

        except Exception as e:

            self.get_logger().error(
                f"Loop error: {str(e)}"
            )

    # ==========================================================
    # HIGH FREQ TASKS
    # ==========================================================

    def update_high_freq_tasks(self):

        # sense_data = mm.SENSE_STATE.get()

        base_data = mm.BASE_STATE.get()

        locomotion_plan_data = mm.LOCOMOTION_PLAN.get()

        # loco_ref = mm.LOCOMOTION_REFERENCE.get()

        self.publish_base_state(base_data)

        self.publish_joints()

        self.publish_locomotion_plan(locomotion_plan_data)

        # self.publish_foot_print(loco_ref)

        # self.publish_gui_state(loco_ref)

    # ==========================================================
    # MID FREQ TASKS
    # ==========================================================

    def update_mid_freq_tasks(self):

        thread_data = mm.THREAD_STATE.get()

        bear_data = {
            'head': mm.HEAD_BEAR_STATE.get(),
            'l_arm': mm.LEFT_ARM_BEAR_STATE.get(),
            'r_arm': mm.RIGHT_ARM_BEAR_STATE.get(),
            'l_leg': mm.LEFT_LEG_BEAR_STATE.get(),
            'r_leg': mm.RIGHT_LEG_BEAR_STATE.get(),
            'left_hand': mm.LEFT_HAND_FTS_STATE.get(),
            'right_hand': mm.RIGHT_HAND_FTS_STATE.get()
        }

        self.publish_thread_state(thread_data)

        self.publish_under_mode()

        self.publish_bear_state(bear_data)

        self.publish_bear_temperature(bear_data)

    # ==========================================================
    # LOW FREQ TASKS
    # ==========================================================

    def update_low_freq_tasks(self):

        batt_data = mm.BATTERY_STATE.get()

        self.publish_battery(batt_data)

    # ==========================================================
    # IMU
    # ==========================================================

    def publish_imu(self, data):

        msg = self.imu_msg

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.header.frame_id = "BASE_LINK"

        vel = data['imu_angular_rate']

        msg.angular_velocity.x = float(vel[0])
        msg.angular_velocity.y = float(vel[1])
        msg.angular_velocity.z = float(vel[2])

        acc = data['imu_acceleration']

        msg.linear_acceleration.x = float(acc[0])
        msg.linear_acceleration.y = float(acc[1])
        msg.linear_acceleration.z = float(acc[2])

        rot = data['imu_rotation_matrix']

        quat = R.from_matrix(rot).as_quat()

        msg.orientation.x = float(quat[0])
        msg.orientation.y = float(quat[1])
        msg.orientation.z = float(quat[2])
        msg.orientation.w = float(quat[3])

        self.base_imu_pub.publish(msg)

    # ==========================================================
    # BASE STATE
    # ==========================================================

    def publish_base_state(self, data):

        msg = self.base_msg

        pos = data['base_position']

        vel = data['base_velocity']

        rot = data['base_rotation_matrix']

        rpy = R.from_matrix(rot).as_euler(
            'xyz',
            degrees=False
        )

        msg.position_x = float(pos[0])
        msg.position_y = float(pos[1])
        msg.position_z = float(pos[2])

        msg.velocity_x = float(vel[0])
        msg.velocity_y = float(vel[1])
        msg.velocity_z = float(vel[2])

        msg.roll = float(rpy[0])
        msg.pitch = float(rpy[1])
        msg.yaw = float(rpy[2])

        msg.angular_rate = float(
            data['base_angular_rate'][2]
        )

        self.base_state_pub.publish(msg)

    # ==========================================================
    # LOCOMOTION PLAN
    # ==========================================================

    def publish_locomotion_plan(self, data):

        msg = LocomotionPlan()
        msg.plan_id = int(data['id'][0])

        msg.com_positions = np.asarray(
            data['com_positions'], dtype=np.float32
        ).ravel(order='C').tolist()

        msg.right_footholds = np.asarray(
            data['right_footholds'], dtype=np.float32
        ).ravel(order='C').tolist()

        msg.left_footholds = np.asarray(
            data['left_footholds'], dtype=np.float32
        ).ravel(order='C').tolist()

        self.locomotion_plan_pub.publish(msg)

    # ==========================================================
    # JOINTS
    # ==========================================================

    def publish_joints(self):

        head = mm.HEAD_JOINT_STATE.get()

        l_arm = mm.LEFT_ARM_JOINT_STATE.get()

        r_arm = mm.RIGHT_ARM_JOINT_STATE.get()

        l_leg = mm.LEFT_LEG_JOINT_STATE.get()

        r_leg = mm.RIGHT_LEG_JOINT_STATE.get()

        l_hand = mm.LEFT_HAND_JOINT_STATE.get()

        r_hand = mm.RIGHT_HAND_JOINT_STATE.get()

        # ------------------------------------------------------
        # THJointState
        # ------------------------------------------------------

        th_msg = THJointState()

        mapping = {
            'head': head,
            'left_arm': l_arm,
            'right_arm': r_arm,
            'left_leg': l_leg,
            'right_leg': r_leg,
            'left_hand': l_hand,
            'right_hand': r_hand
        }

        for name, data in mapping.items():

            ja = JointArray()

            ja.position = data['joint_positions'].tolist()

            ja.velocity = data['joint_velocities'].tolist()

            ja.torque = data['joint_torques'].tolist()

            setattr(th_msg, name, ja)

        self.thjoint_state_pub.publish(th_msg)

        # ------------------------------------------------------
        # JointState
        # ------------------------------------------------------

        pos = np.concatenate([
            head['joint_positions'],
            l_arm['joint_positions'],
            r_arm['joint_positions'],
            l_leg['joint_positions'],
            r_leg['joint_positions'],
            l_hand['joint_positions'],
            r_hand['joint_positions']
        ])

        vel = np.concatenate([
            head['joint_velocities'],
            l_arm['joint_velocities'],
            r_arm['joint_velocities'],
            l_leg['joint_velocities'],
            r_leg['joint_velocities'],
            l_hand['joint_velocities'],
            r_hand['joint_velocities']
        ])

        eff = np.concatenate([
            head['joint_torques'],
            l_arm['joint_torques'],
            r_arm['joint_torques'],
            l_leg['joint_torques'],
            r_leg['joint_torques'],
            l_hand['joint_torques'],
            r_hand['joint_torques']
        ])

        js = self.joint_msg

        js.header.stamp = self.get_clock().now().to_msg()

        js.position = pos.tolist()

        js.velocity = vel.tolist()

        js.effort = eff.tolist()

        self.joint_state_pub.publish(js)

    # ==========================================================
    # BEAR STATE
    # ==========================================================

    def publish_bear_state(self, bear_data):

        msg = BearState()

        mapping = {
            'head': 'head',
            'left_arm': 'l_arm',
            'right_arm': 'r_arm',
            'left_leg': 'l_leg',
            'right_leg': 'r_leg'
        }

        for msg_key, data_key in mapping.items():

            d = bear_data[data_key]

            ba = BearArray()

            ba.positions = d['bear_positions'].tolist()

            ba.velocities = d['bear_velocities'].tolist()

            ba.currents = d['bear_currents'].tolist()

            ba.temperatures = d['bear_temperatures'].tolist()

            ba.voltages = d['bear_voltages'].tolist()

            ba.errors = d['bear_errors'].tolist()

            setattr(msg, msg_key, ba)

        for msg_key, data_key in {
            'left_hand': 'left_hand',
            'right_hand': 'right_hand'
        }.items():

            d = bear_data[data_key]

            ba = BearArray()

            ba.positions = d['fts_positions'].tolist()

            ba.velocities = d['fts_velocities'].tolist()

            ba.currents = d['fts_currents'].tolist()

            ba.temperatures = d['fts_temperatures'].tolist()

            ba.voltages = d['fts_voltages'].tolist()

            ba.errors = d['fts_errors'].tolist()

            setattr(msg, msg_key, ba)

        self.bear_state_pub.publish(msg)

    # ==========================================================
    # UNDER MODE
    # ==========================================================


    def publish_under_mode(self):
        Navigation_Mode = mmn.NAVIGATION_COMMAND.get()
        # navigation_status is a single snapshot of [request_id, status].
        navigation_request_id, navigation_status = Navigation_Mode['navigation_status']
        Manipulation_Status  = mmm.MANIPULATION_STATUS.get()
        under_mode = String()


        if navigation_status == 1:
            under_mode.data = "1" #Auto Navigation: goal accepted!
        if navigation_status == 2:
            under_mode.data = "2" #Auto Navigation: Navigation Task Excuting!
        if navigation_status == 3:
            under_mode.data = "3" #Auto Navigation: Navigation Task canceling!
        if navigation_status == 4:
            under_mode.data = "4" #Auto Navigation: Navigation Task succeed!
        if navigation_status == 5:
            under_mode.data = "5" #Auto Navigation: Navigation Task canceled!
        if navigation_status == 6:
            under_mode.data = "6" #Auto Navigation: Navigation Task failed!


        if Manipulation_Status['status'][0] == 1: # STANDBY
            under_mode.data += "_m1"
        if Manipulation_Status['status'][0] == 2: # GRASPING
            under_mode.data += "_m2"
        if Manipulation_Status['status'][0] == 3: # GRASPED
            under_mode.data += "_m3"

        if Manipulation_Status['status'][0] == 4: # PLACEING
            under_mode.data += "_m4"

        if Manipulation_Status['status'][0] == 5: # PLACED
            under_mode.data += "_m5"

        if Manipulation_Status['status'][0] == 6: # UNREACHABLE
            under_mode.data += "_m6"
            
        if Manipulation_Status['status'][0] == 8: # THINKING
            under_mode.data += "_m8"
            
        if Manipulation_Status['status'][0] == 9: # CANCEL
            under_mode.data += "_m9"
        if Manipulation_Status['status'][0] == 0: # END
            under_mode.data += "_m0"
        self.under_mode_pub.publish(under_mode)

    # ==========================================================
    # GUI STATE
    # ==========================================================

    def publish_gui_state(self, loco_ref):

        state = (
            "stand"
            if loco_ref['locomotion_mode'][0] == 0
            else "walk"
        )

        msg = String()

        msg.data = state

        self.walk_state_pub.publish(msg)

    # ==========================================================
    # FOOT PRINT
    # ==========================================================

    def publish_foot_print(self, loco_ref):

        msg = FootPrintArray()

        l_goal = loco_ref['left_ankle_goal_position']

        r_goal = loco_ref['right_ankle_goal_position']

        goal_fp = FootArray()

        goal_fp.feet = [
            Foot(
                x=float(l_goal[0]),
                y=float(l_goal[1]),
                z=float(l_goal[2])
            ),
            Foot(
                x=float(r_goal[0]),
                y=float(r_goal[1]),
                z=float(r_goal[2])
            )
        ]

        msg.goal_foot_print = [goal_fp]

        self.foot_print_pub.publish(msg)

    # ==========================================================
    # BATTERY
    # ==========================================================

    def publish_battery(self, data):

        msg = BatteryState()

        msg.battery_state = \
            data['battery_statuses'].tolist()

        msg.error_state = \
            data['error_statuses'].tolist()

        msg.battery_voltages = \
            data['battery_voltages'].tolist()

        msg.cell_voltages = \
            data['cell_voltages'].flatten().tolist()

        msg.temperatures = \
            data['temperatures'].tolist()

        msg.discharge_statuses = \
            data['dsg_statuses'].tolist()

        msg.charge_statuses = \
            data['chg_statuses'].tolist()

        msg.max_discharge_currents = \
            data['max_discharge_currents'].tolist()

        msg.max_charge_currents = \
            data['max_charge_currents'].tolist()

        msg.present_currents = \
            data['present_currents'].tolist()

        self.battery_pub.publish(msg)

    # ==========================================================
    # BEAR TEMP
    # ==========================================================

    def publish_bear_temperature(
        self,
        bear_data
    ):

        msg = BearTemperature()

        msg.right_leg_bear_temperature = \
            bear_data['r_leg']['bear_temperatures'].tolist()

        msg.left_leg_bear_temperature = \
            bear_data['l_leg']['bear_temperatures'].tolist()

        msg.right_arm_bear_temperature = \
            bear_data['r_arm']['bear_temperatures'].tolist()

        msg.left_arm_bear_temperature = \
            bear_data['l_arm']['bear_temperatures'].tolist()

        msg.head_bear_temperature = \
            bear_data['head']['bear_temperatures'].tolist()

        self.bear_temp_pub.publish(msg)

    # ==========================================================
    # THREAD STATE
    # ==========================================================

    def publish_thread_state(self, data):

        msg = ThreadState()

        mapping = {
            'bear_head': 'bear_head',
            'bear_left_leg': 'bear_left_leg',
            'bear_right_leg': 'bear_right_leg',
            'bear_left_arm': 'bear_left_arm',
            'bear_right_arm': 'bear_right_arm',
            'fts_right_hand': 'fts_right_hand',
            'fts_left_hand': 'fts_left_hand',
            'sense': 'sense',
            'estimation': 'estimation',
            'control': 'control',
            'locomotion_planner': 'locomotion_planner',
            'locomotion_manager': 'locomotion_manager',
            'manipulation': 'command'
        }

        for mm_key, msg_key in mapping.items():

            setattr(
                msg,
                msg_key,
                int(data[mm_key][0])
            )

        self.thread_state_pub.publish(msg)


# ==============================================================
# MAIN
# ==============================================================

def main():

    rclpy.init()

    node = SharedMemoryPublisher()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
