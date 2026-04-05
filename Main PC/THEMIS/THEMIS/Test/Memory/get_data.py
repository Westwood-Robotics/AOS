#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 5, 2023"
__update__    = "August 25, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Get data from shared memory
'''

import numpy as np
import Test.Memory.memory_manager as mm
import Startup.memory_manager as MM


if __name__ == '__main__':
    # data = mm.JOINT_STATE.get()
    # print(data)

    data = mm.TIME_STATE.get()
    # t = np.array(data['time'])
    t = data['time']
    # print(data)

    while True:
        # data = MM.THREAD_STATE.get()
        # print(data)

        print(t)