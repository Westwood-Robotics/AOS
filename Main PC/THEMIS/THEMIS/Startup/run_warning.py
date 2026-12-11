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
Script for warning of THEMIS, e.g., battery_voltage & bear_temperatures & dxl_temperatures
'''

import lcm
import time
import traceback
import numpy as np
from termcolor import cprint
import Setting.robot_data as RDS
import Startup.memory_manager as MM
from Setting.Macros.dxl_macros import *
from Setting.Macros.bear_macros import *
from Setting.Macros.model_macros import *
from Play.Others.action_commands_t import *


def battery_pct_to_voltage(pct):
    """Map battery percentage to voltage threshold.
    21V = 0%, 26.5V = 50%, 32.8V = 100%
    """
    pct = float(pct)
    if pct <= 50:
        return 21.0 + 0.11 * pct        
    else:
        return 26.5 + 0.126 * (pct - 50) 


def main_loop():

    lc     = lcm.LCM("udpm://239.255.76.67:7667?ttl=1")
    msg    = action_commands_t()
    Themis = RDS.RobotDataManager()

    # --- Publish frequency: critical=3s, warning/overheat/normal=5s ---
    freq_critical     = 3.0   # [s]  stage 2 critical battery
    freq_normal       = 60.0   # [s]  stage 1 warning / overheat / normal
    last_publish_time = 0.0

    while True:

        # --- Read thresholds from config ---
        system_config        = MM.USER_COMMAND.get()
        power                = bool(system_config["enable_warning"][0])
        safety_vol_first_pct = float(system_config["battery_warning_pct"][0])
        safety_temp          = float(system_config["motor_temp_warning_c"][0])

        safety_vol_first  = battery_pct_to_voltage(safety_vol_first_pct)  # [V]  reminder, can be disabled
        safety_vol_second = battery_pct_to_voltage(10)                    # [V]  10%, can not be disabled
        
        Themis.update_battery_states()
        Themis.update_bear_states(chains=ROBOT_CHAIN_LIST)
        Themis.update_dxl_states(chains=ROBOT_DXL_ID_LIST) 

        battery_voltage   = Themis.battery['battery_voltages'] # [V]  1~2x battery
        bear_temperatures = np.array([Themis.bear_temperature[i] for i in ROBOT_BEAR_ID_LIST])  # [°C]
        dxl_temperatures  = np.array([Themis.dxl_temperature [i] for i in ROBOT_DXL_ID_LIST])   # [°C]
        
        print(f"bear_temperatures:{bear_temperatures}")
        print(f"dxl_temperatures:{dxl_temperatures}")
        print(f"battery_voltage:{battery_voltage}")
        
        max_voltage = float(np.max(np.clip(battery_voltage, 21.0, 33))) # only the battery with the highest voltage participates in the alarm

        if 21.0 < max_voltage <= safety_vol_second:
            data = -2       # critical low battery, always on
        elif power and max_voltage <= safety_vol_first and max_voltage > 21.0:
            data = -1       # low battery warning, can be disabled via WARNING_POWER
        elif np.any(bear_temperatures >= safety_temp) or np.any(dxl_temperatures >= safety_temp):
            data = -3       # motor overheat
        else:
            time.sleep(0.1)
            continue
        
        print(f"data:{data}")
        # Publish with frequency control
        now = time.time()
        interval = freq_critical if data == -2 else freq_normal
        if now - last_publish_time >= interval:
            msg.command_code = data
            msg.utime = 2000
            lc.publish("POSTURE", msg.encode())
            last_publish_time = now
        
        time.sleep(0.1)

if __name__ == '__main__':
    try:
        main_loop()
    except (Exception, KeyboardInterrupt) as error:
        traceback.print_exc()
        cprint("THREAD IN ERROR! TERMINATE NOW!", 'red')
        MM.THREAD_STATE.set({'warning': np.array([2])}, opt='only')  # thread in error