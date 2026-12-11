#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "March 23, 2026"
__update__    = "September 16, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Pre-generate the shared memory segments in advance
'''

import numpy as np
from Library.SHARED_MEMORY import Manager as shared_memory_manager

# Manipulation Command
MANIPULATION_COMMAND = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='MANIPULATION_CMD', init=False)
MANIPULATION_COMMAND.add_block(name='timestamp',    data=np.zeros(1))

MANIPULATION_COMMAND.add_block(name='command',      data=np.zeros(1))
MANIPULATION_COMMAND.add_block(name='location',     data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name='axis',         data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name="velocity_pct", data=np.zeros(1))
MANIPULATION_COMMAND.add_block(name="offset_r",     data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name="offset_l",     data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name="box_offset_r", data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name="box_offset_l", data=np.zeros(3))
MANIPULATION_COMMAND.add_block(name="grasp_check",  data=np.zeros(1))

# Manipulation Status
MANIPULATION_STATUS = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='MANIPULATION_STATUS', init=False)
MANIPULATION_STATUS.add_block(name='timestamp', data=np.zeros(1))

MANIPULATION_STATUS.add_block(name='status',           data=np.zeros(1))
MANIPULATION_STATUS.add_block(name='mani_navi_status', data=np.array([1.0,1.0]))
MANIPULATION_STATUS.add_block(name='holding_status',   data=np.array([1.0,1.0]))
MANIPULATION_STATUS.add_block(name='tracking_enable',  data=np.zeros(1))


# Vision Interaction Command
GRASP_POINTS_STATE = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='GRASP_POINTS_STATE', init=False)
GRASP_POINTS_STATE.add_block(name='timestamp', data=np.zeros(1))

GRASP_POINTS_STATE.add_block(name='tracking_status',     data=np.zeros(1))   
GRASP_POINTS_STATE.add_block(name='camera_yaw_rad',      data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name='camera_pitch_rad',    data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name="left_pose",           data=np.zeros(70))
GRASP_POINTS_STATE.add_block(name="right_pose",          data=np.zeros(70))
GRASP_POINTS_STATE.add_block(name="grasp_gesture",       data=np.zeros(4))
GRASP_POINTS_STATE.add_block(name="traj_count",          data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name="left_traj",           data=np.zeros(3500)) 
GRASP_POINTS_STATE.add_block(name="right_traj",          data=np.zeros(3500)) 
GRASP_POINTS_STATE.add_block(name="grasp_command",       data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name="grasped_status",      data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name="container_status",    data=np.zeros(2))
GRASP_POINTS_STATE.add_block(name="current_task_status", data=np.ones(1))
GRASP_POINTS_STATE.add_block(name="box_lifted",          data=np.ones(1))

MEMORY_SEGMENT_LIST = [MANIPULATION_COMMAND, MANIPULATION_STATUS,GRASP_POINTS_STATE]

def init():
    """
    Initialize if main
    """
    MANIPULATION_COMMAND.initialize = True
    MANIPULATION_STATUS.initialize  = True
    GRASP_POINTS_STATE.initialize   = True


def connect():
    """
    Connect and create segment
    """
    MANIPULATION_COMMAND.connect_segment()
    MANIPULATION_STATUS.connect_segment()
    GRASP_POINTS_STATE.connect_segment()


if __name__ == '__main__':
    init()
    connect()
else:
    connect()
