#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "January 5, 2026"
__update__    = "January 5, 2026"
__project__   = "AOS"
__version__   = "0.2.4"
__status__    = "Production"

'''
Script for bias calibration of IMU (DO NOT MOVE IMU IN CALIBRATION!!!) lite version
'''

# import time
import traceback
# from Library.THEMIS_SENSE.IMU.MSCL import mscl
from Setting.Macros.constant_macros import *
from Library.THEMIS_SENSE.IMU import Manager as imu_sense_manager


if __name__ == '__main__':
    try:
        succeed = False

        ism = imu_sense_manager.IMUSenseManager(port=IMU_PORT, baudrate=115200)

        t = 30  # sample time [sec]
            
        packet = ism.node.getDataPackets(1000)
        # print()

        # omega_bias = ism.node.getGyroBias()
        # print("SAVED GYROSCOPE BIAS: {:+.8f} {:+.8f} {:+.8f}".format(omega_bias.x(), omega_bias.y(), omega_bias.z()))

        ism.node.captureGyroBias(t * 1000)
        omega_bias = ism.node.getGyroBias()

        # print("IMU CALIBRATION DONE!")
        # print("NEW GYROSCOPE BIAS: {:+.8f} {:+.8f} {:+.8f}".format(omega_bias.x(), omega_bias.y(), omega_bias.z()))

        # confirm = input("Save bias? (y/n) ")
        # if confirm != 'y':
        #     ism.disconnect()
        #     exit()

        ism.node.setGyroBias(omega_bias)
        ism.node.saveSettingsAsStartup()

        # print("GYROSCOPE BIAS SAVED.")

        ism.disconnect()

        succeed = True
    except:
        traceback.print_exc()
    finally:
        print(succeed)