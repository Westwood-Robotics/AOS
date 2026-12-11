#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 10, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Reset shared memory to default
'''

import numpy as np
from Play.config import *
try:
    import Startup.memory_manager as MM
except:
    import os
    import time
    os.system("python3 -m Startup.memory_manager")
    time.sleep(1)
    import Startup.memory_manager as MM

if HARDWARE:
    
    try:
        import Play.Navigation.memory_manager as MMN
    except:
        import os
        import time
        os.system("python3 -m Play.Navigation.memory_manager")
        time.sleep(1)
        import Play.Navigation.memory_manager as MMN

    try:
        import Play.Manipulation.memory_manager as MMM
    except:
        import os
        import time
        os.system("python3 -m Play.Manipulation.memory_manager")
        time.sleep(1)
        import Play.Manipulation.memory_manager as MMM


if __name__ == '__main__':
    MEMORY_SEGMENT_RESET_LIST = MM.MEMORY_SEGMENT_LIST.copy()
    MEMORY_SEGMENT_RESET_LIST.remove(MM.THREAD_STATE)
    
    for mem_seg in MEMORY_SEGMENT_RESET_LIST:
        mem_seg.set(opt='default')

    MM.THREAD_STATE.set({'simulation':     np.zeros(1),
                         'bear_right_leg': np.zeros(1),
                         'bear_left_leg':  np.zeros(1),
                         'bear_right_arm': np.zeros(1),
                         'bear_left_arm':  np.zeros(1),
                         'bear_head':      np.zeros(1),
                         'dxl_right_hand': np.zeros(1),
                         'dxl_left_hand':  np.zeros(1),
                         'sense':          np.zeros(1),
                         'estimation':     np.zeros(1),
                         'control':        np.zeros(1),
                        #  'locomotion':     np.zeros(1),
                         'locomotion_manager': np.zeros(1),
                         'locomotion_planner': np.zeros(1),
                         'manipulation':   np.zeros(1),
                         'command':        np.zeros(1)}, opt='update')
    
    if HARDWARE:

        NAVIGATION_MEMORY_SEGMENT_RESET_LIST = MMN.MEMORY_SEGMENT_LIST.copy()
        for mem_seg in NAVIGATION_MEMORY_SEGMENT_RESET_LIST:
            mem_seg.set(opt='default')

        MANIPULATION_MEMORY_SEGMENT_RESET_LIST = MMM.MEMORY_SEGMENT_LIST.copy()
        for mem_seg in MANIPULATION_MEMORY_SEGMENT_RESET_LIST:
            mem_seg.set(opt='default')