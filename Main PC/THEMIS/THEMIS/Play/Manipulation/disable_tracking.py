#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 24, 2025"
__update__    = "January 26, 206"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Disable tracking in manipulation
'''

import numpy as np
import Play.Manipulation.memory_manager as MMM


if __name__ == '__main__':
    MMM.MANIPULATION_STATUS.set({'tracking_enable': np.array([0.])}, opt='update')