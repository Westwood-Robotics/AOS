#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "September 24, 2025"
__update__    = "January 22, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Script that holds useful manipulation macros
'''

import numpy as np
# from Play.config import *
import Library.ROBOT_MODEL.THEMIS_kinematics as KIN
from collections import defaultdict
from Setting.Macros.model_macros import *


# ==================================================
# ==================================================
# IN SIMULATION?
# ==================================================
# ==================================================
from subprocess import Popen, PIPE, STDOUT
cmd = "python3 -m Play.config"
proc = Popen(cmd.split(' '), stdout=PIPE, stderr=PIPE)
(output, error) = proc.communicate()
config = output.decode("utf-8").split()
SIMULATION = True if config[0] == "True" else False
HARDWARE = not SIMULATION
# print(config, SIMULATION, HARDWARE)


# ==================================================
# ==================================================
# MANIPULATION STATE
# ==================================================
# ==================================================
# ------------------------------
# MODE
# ------------------------------
POSE = 100
GRIP = 101

MODE_LIST = [POSE, GRIP]

# ------------------------------
# PHASE
# ------------------------------
SWING      = 0
STANDBY    = 1
REACH      = 2
HOLD       = 3

# ------------------------------
# ARM
# ------------------------------
RIGHT = +1
LEFT  = -1

# ------------------------------
# HAND
# ------------------------------
HAND_SWING = 0


# ==================================================
# ==================================================
# NOMINAL POSE
# ==================================================
# ==================================================

# ------------------------------
# POSE ID
# ------------------------------
IDLE = 10
# WORK = 11
TRANSITION = 12

# ------------------------------
# HAND POSITION & ORIENTATION
# ------------------------------
NOMINAL_HAND_POSITION    = defaultdict(lambda: defaultdict(int))
NOMINAL_HAND_ORIENTATION = defaultdict(lambda: defaultdict(int))

NOMINAL_HAND_POSITION[HOLD][RIGHT]    = np.array([0.07, -0.19, -0.23]) if HARDWARE else np.array([0.07, -0.19, -0.20])
NOMINAL_HAND_ORIENTATION[HOLD][RIGHT] = np.array([0.00,  0.00,  0.20])

R2L_P = np.diag([+1., -1., +1.])
R2L_O = np.diag([-1., +1., -1.])
for idx in [HOLD]:
    NOMINAL_HAND_POSITION[idx][LEFT] = R2L_P @ NOMINAL_HAND_POSITION[idx][RIGHT]

    valr = NOMINAL_HAND_ORIENTATION[idx][RIGHT]
    vall = R2L_O @ NOMINAL_HAND_ORIENTATION[idx][RIGHT]
    NOMINAL_HAND_ORIENTATION[idx][RIGHT] = MF.Rz(valr[2]) @ MF.Ry(valr[1]) @ MF.Rx(valr[0])
    NOMINAL_HAND_ORIENTATION[idx][LEFT]  = MF.Rz(vall[2]) @ MF.Ry(vall[1]) @ MF.Rx(vall[0])

# ------------------------------
# JOINT POSITION
# ------------------------------
NOMINAL_ARM_POSE = defaultdict(lambda: defaultdict(int))
NOMINAL_ARM_POSE[IDLE][RIGHT]    = np.array([-0.20, +1.40, +1.57, +0.40, -0.00, -0.00, -1.50])
NOMINAL_ARM_POSE[STANDBY][RIGHT] = np.array([-0.60, +1.40, +1.57, +1.40, -0.00, +0.75, -1.50])
# NOMINAL_ARM_POSE[STANDBY][RIGHT] = np.array([-0.50, +1.30, +1.31, +1.16, 0.44, +0.97, -1.71])

NOMINAL_ARM_POSE[HOLD][RIGHT], e = KIN.hand_IK(+1, 1, NOMINAL_HAND_ORIENTATION[HOLD][RIGHT], NOMINAL_HAND_POSITION[HOLD][RIGHT], NOMINAL_ARM_POSE[STANDBY][RIGHT], 1.30)
# print(NOMINAL_ARM_POSE[HOLD][RIGHT])

R2L_J = np.diag([+1., -1., -1., -1., -1., -1., -1.])
for idx in [IDLE, STANDBY, HOLD]:
    NOMINAL_ARM_POSE[idx][LEFT] = R2L_J @ NOMINAL_ARM_POSE[idx][RIGHT]

for idx in [IDLE, STANDBY]:
    for ARM in [RIGHT, LEFT]:
        val = KIN.chain_TF(2 * ARM, 1, np.eye(4), NOMINAL_ARM_POSE[idx][ARM])
        NOMINAL_HAND_POSITION[idx][ARM]    = val[-1, 0:3,   3]
        NOMINAL_HAND_ORIENTATION[idx][ARM] = val[-1, 0:3, 0:3]

# for ARM in [RIGHT, LEFT]:
#     NOMINAL_HAND_POSITION[WORK][ARM]    = np.array(NOMINAL_HAND_POSITION[STANDBY][ARM])
#     NOMINAL_HAND_ORIENTATION[WORK][ARM] = np.array(NOMINAL_HAND_ORIENTATION[STANDBY][ARM])

#     NOMINAL_ARM_POSE[WORK][ARM], e = KIN.hand_IK(ARM, 1, NOMINAL_HAND_ORIENTATION[WORK][ARM], NOMINAL_HAND_POSITION[WORK][ARM], NOMINAL_ARM_POSE[STANDBY][ARM])

# print(NOMINAL_ARM_POSE[WORK][RIGHT])
print(NOMINAL_HAND_POSITION[STANDBY][RIGHT])

NOMINAL_HAND_POSE = defaultdict(lambda: defaultdict(int))

NOMINAL_HAND_POSE[IDLE][RIGHT]       = np.array([2.00, 1.80, 2.00, 1.80, 2.00, 1.80, +0.10])
NOMINAL_HAND_POSE[STANDBY][RIGHT]    = np.array([0.80, 0.40, 0.80, 0.40, 0.80, 0.40, +3.20])
NOMINAL_HAND_POSE[HOLD][RIGHT]       = np.array([1.60, 1.00, 1.60, 1.00, 1.60, 1.00, +3.20])
NOMINAL_HAND_POSE[TRANSITION][RIGHT] = np.array([1.60, 0.00, 1.60, 0.00, 1.60, 0.00, +0.10])

R2L_J = np.diag([+1., +1., +1., +1., +1., +1., +1.])
for idx in [IDLE, STANDBY, HOLD, TRANSITION]:
    # NOMINAL_HAND_POSE[idx][RIGHT][-1] += 2.80

    NOMINAL_HAND_POSE[idx][LEFT] = R2L_J @ NOMINAL_HAND_POSE[idx][RIGHT]