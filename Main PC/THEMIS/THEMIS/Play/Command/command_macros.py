#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "August 25, 2025"
__update__    = "August 25, 2025"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Script that holds useful demo macros
'''

from Play.config import *
from Setting.Macros.model_macros import *
from Setting.Macros.locomotion_macros import *


# ==================================================
# ==================================================
# TOP-LEVEL
# ==================================================
# ==================================================

COM_POSITION_X     = 0
COM_POSITION_Y     = 1
COM_POSITION_Z     = 2

BASE_ORIENTATION_X = 3
BASE_ORIENTATION_Y = 4
BASE_ORIENTATION_Z = 5

COM_VELOCITY_X     = 6
COM_VELOCITY_Y     = 7
BASE_YAW_RATE      = 8

FOOT_YAW_RIGHT     = 9
FOOT_YAW_LEFT      = 10

FOOT_CLEARANCE_X   = 11
FOOT_CLEARANCE_Y   = 12

HEAD_PITCH         = 13
HEAD_YAW           = 14

PARAMETER_ID_LIST      = range(15)
PARAMETER_INCREMENT    = [ 0.01,  0.01,  0.01,       1,     1,     1,    0.01,  0.01,     5,       1,     1,    0.01,  0.01,    0.05,  0.05]
PARAMETER_DEFAULT      = [ 0.00,  0.00,  0.00,       0,     0,     0,    0.00,  0.00,     0,       0,     0,    0.00,  0.00,    0.00,  0.00]
PARAMETER_MAX          = [ 0.00,  0.00,  0.05,      10,    20,    15,    0.20,  0.20,    15,       5,     5,    0.01,  0.04,    0.00,  1.00]
PARAMETER_MIN          = [-0.00, -0.00, -0.20,     -10,   -10,   -15,   -0.20, -0.20,   -15,      -5,    -5,   -0.01, -0.01,   -0.90, -1.00]
PARAMETER_BUTTON_PLUS  = [  'g',   'j',   'l',     'y',   'i',   'p',     'w',   'a',   'q',     'x',   'v',     'm',   '.',    'as',  'bs']
PARAMETER_BUTTON_MINUS = [  'f',   'h',   'k',     't',   'u',   'o',     's',   'd',   'e',     'z',   'c',     'n',   ',',    'ws',  'es']
PARAMETER_TYPE         = ['len', 'len', 'len',   'ang', 'ang', 'ang',   'len', 'len', 'ang',   'ang', 'ang',   'len', 'len',   'ang', 'ang']
PARAMETER_RECOVER      = [  'y',   'y',   'y',     'y',   'y',   'y',     'y',   'y',   'y',     'y',   'y',     'y',   'y',     'y',   'y']

PARAMETER_MODE_LIST = {COM_POSITION_X:     [STAND],
                       COM_POSITION_Y:     [STAND],
                       COM_POSITION_Z:     [STAND],
                       BASE_ORIENTATION_X: [STAND],
                       BASE_ORIENTATION_Y: [STAND],
                       BASE_ORIENTATION_Z: [STAND],
                       COM_VELOCITY_X:     [WALK],
                       COM_VELOCITY_Y:     [WALK],
                       BASE_YAW_RATE:      [WALK],
                       FOOT_YAW_RIGHT:     [WALK],
                       FOOT_YAW_LEFT:      [WALK],
                       FOOT_CLEARANCE_X:   [WALK],
                       FOOT_CLEARANCE_Y:   [WALK],
                       HEAD_PITCH:         [STAND, WALK],
                       HEAD_YAW:           [STAND, WALK]}

COM_VELOCITY_LIMIT          = {WALK: [+0.40, -0.20, +0.10, -0.10]} if HARDWARE else {WALK: [+1.00, -0.30, +0.15, -0.15]}  # [vx_max, vx_min, vy_max, vy_min]
COM_VELOCITY_COMPENSATION   = {WALK: [+0.000, -0.000]}             if HARDWARE else {WALK: [+0.000, +0.000]}              # [vx_offset, vy_offset]
FOOT_CLEARANCE_COMPENSATION = {WALK: [+0.000, +0.000]}             if HARDWARE else {WALK: [+0.000, +0.000]}              # [dx_offset, dy_offset]


if __name__ == '__main__':
    print(COM_VELOCITY_COMPENSATION[WALK], FOOT_CLEARANCE_COMPENSATION[WALK])