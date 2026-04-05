#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 24, 2025"
__update__    = "September 24, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Pre-generate the shared memory segments in advance
'''

import numpy as np
from Library.SHARED_MEMORY import Manager as shared_memory_manager

# Manipulation Command
# MANIPULATION_COMMAND = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='MANIPULATION_COMMAND', init=False)
# MANIPULATION_COMMAND.add_block(name='timestamp', data=np.zeros(1))

# MANIPULATION_COMMAND.add_block(name='command',  data=np.zeros(1))
# MANIPULATION_COMMAND.add_block(name='location', data=np.zeros(3))
# MANIPULATION_COMMAND.add_block(name='axis',     data=np.zeros(3))


# Manipulation Status
MANIPULATION_STATUS = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='MANIPULATION_STATUS', init=False)
MANIPULATION_STATUS.add_block(name='timestamp', data=np.zeros(1))

MANIPULATION_STATUS.add_block(name='status',          data=np.zeros(1))
MANIPULATION_STATUS.add_block(name='tracking_enable', data=np.zeros(1))


GRASP_POINTS_STATE = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='GRASP_POINTS_STATE', init=False)
GRASP_POINTS_STATE.add_block(name='timestamp', data=np.zeros(1))

GRASP_POINTS_STATE.add_block(name='location',         data=np.zeros(3))
GRASP_POINTS_STATE.add_block(name='tracking_status',  data=np.zeros(1))   
GRASP_POINTS_STATE.add_block(name='target_pose',      data=np.zeros(3))
GRASP_POINTS_STATE.add_block(name='camera_yaw_rad',   data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name='camera_pitch_rad', data=np.zeros(1))
GRASP_POINTS_STATE.add_block(name='direction_point1', data=np.zeros(3))
GRASP_POINTS_STATE.add_block(name='direction_point2', data=np.zeros(3))


MEMORY_SEGMENT_LIST = [MANIPULATION_STATUS, GRASP_POINTS_STATE]


def init():
    """
    Initialize if main
    """
    # MANIPULATION_COMMAND.initialize = True
    MANIPULATION_STATUS.initialize = True
    GRASP_POINTS_STATE.initialize = True


def connect():
    """
    Connect and create segment
    """
    # MANIPULATION_COMMAND.connect_segment()
    MANIPULATION_STATUS.connect_segment()
    GRASP_POINTS_STATE.connect_segment()


if __name__ == '__main__':
    init()
    connect()
else:
    connect()