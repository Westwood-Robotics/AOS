#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "November 3, 2023"
__update__    = "September 11, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Script that holds useful constant macros
'''

import numpy as np
import serial.tools.list_ports


# ==================================================
# ==================================================
# π
# ==================================================
# ==================================================
PI   = np.pi
PI_2 = PI / 2.
PI_3 = PI / 3.
PI_4 = PI / 4.

PI2 = PI * 2.
PI3 = PI * 3.

DEG2RAD = PI / 180.
RAD2DEG = 180. / PI


# ==================================================
# ==================================================
# GRAVITY
# ==================================================
# ==================================================
GRAVITY_ACCEL = 9.81


# ==================================================
# ==================================================
# SERIAL PORT
# ==================================================
# ==================================================
LEG_R_BEAR_PORT = '/dev/serial/by-id/usb-Westwood_Robotics_USB2BEAR_Boosted_UB0001-if00-port0'
LEG_L_BEAR_PORT = '/dev/serial/by-id/usb-Westwood_Robotics_USB2BEAR_Boosted_UB0002-if00-port0'
ARM_R_BEAR_PORT = '/dev/serial/by-id/usb-Westwood_Robotics_USB2BEAR_Boosted_UB0003-if00-port0'
ARM_L_BEAR_PORT = '/dev/serial/by-id/usb-Westwood_Robotics_USB2BEAR_Boosted_UB0004-if00-port0'
HEAD_BEAR_PORT  = '/dev/serial/by-id/usb-Westwood_Robotics_USB2BEAR_Boosted_UB0005-if00-port0'
HAND_R_FTS_PORT = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_EN-R-if00-port0'
HAND_L_FTS_PORT = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_EN-L-if00-port0'
IMU_PORT        = '/dev/ttyACM0'
BATTERY_PORT    = '/dev/ttyACM1'
PICO_PORT       = '/dev/ttyACM2'
for p in list(serial.tools.list_ports.comports()):
    if 'Lord' in p.description:
        IMU_PORT = p.device
    elif 'Pico W' in p.description:
        BATTERY_PORT = p.device
    elif 'Pico' in p.description:
        PICO_PORT = p.device

BEAR_BAUDRATE    = 8000000
FTS_BAUDRATE     = 1000000
BATTERY_BAUDRATE = 115200
PICO_BAUDRATE    = 115200
IMU_BAUDRATE     = 115200


# ==================================================
# ==================================================
# IMU
# ==================================================
# ==================================================

# ------------------------------
# Config
# ------------------------------
ACCEL_BIAS = True      # if considering accelerometer bias or not (need to recompile THEMIS_ESTIAMTION_KF_AOT.py if changed)