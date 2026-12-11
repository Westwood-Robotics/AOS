#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 18, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Play Configuration
'''

SIMULATION = False   # if in simulation or not
GAMEPAD    = True    # if using gamepad or not
ESTIMATION = True    # if using estimator or not (only for simulation)

HARDWARE = not SIMULATION
if HARDWARE:
    ESTIMATION = True


if __name__ == '__main__':
    print(SIMULATION, GAMEPAD, ESTIMATION)