#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "February 24, 2026"
__update__    = "September 16, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Hand Controller API
ATTENTION: do not make changes to this file unless you know what you are doing :)
'''

import Library.HAND_CONTROLLER.grasp as GC

_manager = GC.GraspDataManager()

def get_grasp_status():
    """
    Get the current operational and physical status of the grasp controller.

    RETURN:
    idle          (str) - Controller execution state: "IDLE" or "Running"
    grasped       (str) - Physical contact state: "No grasped" or "Grasped"
    force_reached (str) - Target force state: "Force no reached" or "Force reached"
    drop_monitor  (str) - Object drop detection state: "No running", "Lost", or "No lost"
    """
    return _manager.update_grasp_status()


def set_grasp_side(side="left"):
    """
    Select which hand to control.

    ARGUMENT:
    side (str) - Target hand. Options: "left" or "right". Default is "left".

    RETURN:
    None
    """
    _manager.set_grasp_side(side=side)


def set_grasp_posture(execute_flag, closure_flag, posture="pinch_concave"):
    """
    Set the specific grasp posture for the robotic hand.

    ARGUMENT:
    execute_flag (int) - 1 to execute the command immediately, 0 to stage it. Default is 0.
    closure_flag (int) - 1 to execute the command immediately, 0 to stage it. Default is 0.
    posture      (str) - Target posture.
                         Options: "pinch_concave", "pinch_convex",
                                  "tripod_concave", "tripod_convex", "align". Default is "pinch_concave".

    RETURN:
    None
    """
    _manager.set_grasp_posture(execute_flag, closure_flag, posture)


def set_grasp_force(execute_flag, force):
    """
    Set the target grasping force.

    ARGUMENT:
    execute_flag (int)   - 1 to execute the command immediately, 0 to stage it. Default is 1.
    force        (float) - Target continuous force value (Unit: N/Torque rating,typically in the range [0, 10]).

    RETURN:
    None
    """
    _manager.set_grasp_force(execute_flag, force)


def set_force_velocity_thresholds(force_th=None, velocity_th=None):
    """
    Set the force and velocity thresholds for contact and drop detection.

    ARGUMENT:
    force_th    (float) - Threshold for torque/force detection. Default is 0.2.
    velocity_th (float) - Threshold for joint velocity detection. Default is 0.2.

    RETURN:
    None
    """
    _manager.set_force_velocity_th(force_th, velocity_th)


def set_grasp_speed_coefficient(ns):
    """
    Set the overall speed coefficient for the grasping motion.

    ARGUMENT:
    ns (int/float) - Speed coefficient, typically in the range [20, 100]. Default 100.

    RETURN:
    None
    """
    _manager.set_grasp_ns(ns)


def set_grasp_open(is_open):
    """
    Trigger the hand to open completely.

    ARGUMENT:
    is_open (int) - 1 to trigger the open action, 0 to ignore. Default is 0.

    RETURN:
    None
    """
    _manager.set_grasp_open(is_open)


def set_grasp_zero(is_zero):
    """
    Trigger the hand to return to its hardware zero/home position.

    ARGUMENT:
    is_zero (int) - 1 to trigger the return-to-zero action, 0 to ignore. Default is 0.

    RETURN:
    None
    """
    _manager.set_grasp_zero(is_zero)
    
def set_grasp_ready(is_ready):
    """
    Trigger the hand to return to its hardware ready position.

    ARGUMENT:
    is_ready (int) - 1 to trigger the ready action, 0 to ignore. Default is 0.

    RETURN:
    None
    """
    _manager.set_grasp_ready(is_ready)


def set_grasp_start(is_start):
    """
    Trigger the automatic grasping pipeline based on previously set configurations.

    ARGUMENT:
    is_start (int) - 1 to start the grasp pipeline, 0 to stop or standby. Default is 0.

    RETURN:
    None
    """
    _manager.set_grasp_start(is_start)
