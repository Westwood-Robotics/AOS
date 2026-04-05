#!usr/bin/env python
__author__    = "Westwoodrobotics"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "February 25, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Pre-generate the shared memory segments in advance
'''

import numpy as np
from Library.SHARED_MEMORY import Manager as shared_memory_manager

# Navigation Command
NAVIGATION_COMMAND = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='NAVIGATION_COMMAND', init=False)
NAVIGATION_COMMAND.add_block(name='horizontal_velocity',     data=np.zeros(2))
NAVIGATION_COMMAND.add_block(name='yaw_rate',                data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='in_avaliable_region',     data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='navigation_mode',         data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='head_yaw',                data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='head_pitch',              data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='navigation_status',       data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='navigation',              data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='horizontal_velocity_apf', data=np.zeros(2))


VISUAL_ESTIMATION = shared_memory_manager.SharedMemoryManager(robot_name='THEMIS', seg_name='VISUAL_ESTIMATION', init=False)
VISUAL_ESTIMATION.add_block(name='base_euler_angles', data=np.zeros(3))


MEMORY_SEGMENT_LIST = [NAVIGATION_COMMAND, VISUAL_ESTIMATION]


def init():
    """
    Initialize if main
    """
    NAVIGATION_COMMAND.initialize = True
    VISUAL_ESTIMATION.initialize = True


def connect():
    """
    Connect and create segment
    """
    NAVIGATION_COMMAND.connect_segment()
    VISUAL_ESTIMATION.connect_segment()


if __name__ == '__main__':
    init()
    connect()
else:
    connect()