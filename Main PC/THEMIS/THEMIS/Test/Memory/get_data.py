#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 5, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Get data from shared memory
'''

import numpy as np
#import Test.Memory.memory_manager as mm
import Play.Navigation.memory_manager as MM
import time


if __name__ == '__main__':
    # data = mm.JOINT_STATE.get()
    # print(data)

    
    # t = np.array(data['time'])
    #t = data['time']
    # print(data)

    while True:
        # data = MM.THREAD_STATE.get()
        data = MM.NAVIGATION_COMMAND.get()
        print(data)
        time.sleep(2)
