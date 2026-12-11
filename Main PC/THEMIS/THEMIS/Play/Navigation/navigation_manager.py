#!/usr/bin/env python3
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "Sep 10, 2026"
__update__    = "Sep 17, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

import argparse
import copy
import json
import math
import re
import shutil
import sys
import threading
import time
import unicodedata
from collections import deque
from uuid import uuid4

import numpy as np
import rclpy
import tf2_ros
import tf_transformations
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped, Twist, Vector3Stamped
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from unique_identifier_msgs.msg import UUID
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy,
                       QoSHistoryPolicy, QoSReliabilityPolicy)
from rclpy.task import Future
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from tf_transformations import euler_from_quaternion, quaternion_from_euler

import Startup.memory_manager as MM
import Play.Navigation.memory_manager as MMN
import Library.MATH_FUNCTION.math_function as MF
from Play.Command.command_macros import STAND, WALK, NORMAL, GLOBAL, MOVETO

PI = math.pi
STATUS_NAMES = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
                4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class NavigationDashboard:
    """One terminal writer; ROS callbacks only update small state snapshots."""

    SECTIONS = (
        ('NAVIGATION', ('SHM nav_mode', 'Mode change', 'Control', 'Nav2', 'Progress', 'MOVETO')),
        ('POSE & COMMAND', ('Goal', 'Goal UUID', 'Robot', 'Commands')),
        ('USER_COMMAND / 10s HISTORY: old -> now; value [min,max]',
         ('Vx m/s', 'Vy m/s', 'Yaw deg unwrap', 'Wz deg/s')),
        ('DATA & HEALTH', ('Input age', 'Odometry', 'TF', 'Obstacle local', 'Control detail')),
        ('RECENT EVENTS', ('Last event', 'Last warning')),
    )
    COLORS = {'reset': '\033[0m', 'border': '\033[90m', 'label': '\033[37m',
              'heading': '\033[1;36m', 'number': '\033[36m', 'good': '\033[32m',
              'warning': '\033[33m', 'error': '\033[1;31m', 'muted': '\033[90m'}
    TOKENS = re.compile(
        r'\b(?:UNAVAILABLE|FAILED|ERROR|INVALID|ABORTED|REJECTED|TIMEOUT|'
        r'WAITING|PENDING|CANCELING|CANCELED|SENDING|QUEUED|'
        r'READY|OK|APPLIED|SUCCEEDED|EXECUTING|ACCEPTED|'
        r'IDLE|DISABLED|UNKNOWN|True|False)\b|(?<![\w/])-?\d+(?:\.\d+)?')

    def __init__(self, enabled=True, frequency=5.0):
        self.enabled = enabled and sys.stdout.isatty()
        self.period = 1.0 / frequency
        self._lock = threading.Lock()
        self._rows = {}
        self._events = {'Last event': '--', 'Last warning': '--'}
        self._event_severity = {'Last event': 'info', 'Last warning': 'warning'}
        self._stop = threading.Event()
        self._thread = None
        self._history = {label: deque(maxlen=256) for label in
                         ('Vx m/s', 'Vy m/s', 'Yaw deg unwrap', 'Wz deg/s')}
        self._yaw_sample = None
        for label in ('SHM nav_mode', 'Mode change', 'Control', 'Nav2', 'Goal', 'Progress', 'Robot', 'Commands',
                      'Input age', 'Odometry', 'TF', 'Obstacle local', 'MOVETO'):
            self._rows[label] = '--'

    def update(self, label, value):
        with self._lock:
            self._rows[label] = str(value)

    def event(self, name, severity, message):
        if severity == 'debug':
            return
        label = 'Last warning' if severity in ('warning', 'error', 'fatal') else 'Last event'
        with self._lock:
            self._events[label] = f'{time.strftime("%H:%M:%S")} [{name}] {message}'
            self._event_severity[label] = severity

    def sample_commands(self, command, stamp=None):
        """Read-only display samples of SHM fields, not measured robot velocity."""
        stamp = time.monotonic() if stamp is None else stamp
        def number(key, index=0):
            try:
                value = float(np.asarray(command[key]).reshape(-1)[index])
                return value if math.isfinite(value) else None
            except (KeyError, ValueError, TypeError, IndexError):
                return None
        yaw = number('base_yaw')
        wz = number('base_yaw_rate')
        with self._lock:
            if yaw is not None:
                if self._yaw_sample is not None and stamp - self._yaw_sample[0] <= 0.7:
                    previous = self._yaw_sample[1]
                    yaw = previous + math.atan2(math.sin(yaw - previous), math.cos(yaw - previous))
                self._yaw_sample = (stamp, yaw)
            else:
                self._yaw_sample = None
            values = (number('horizontal_velocity', 0), number('horizontal_velocity', 1),
                      math.degrees(yaw) if yaw is not None else None,
                      math.degrees(wz) if wz is not None else None)
            for history, value in zip(self._history.values(), values):
                history.append((stamp, value))
                while history and history[0][0] < stamp - 10.7:
                    history.popleft()

    @staticmethod
    def _trend(samples, columns, now, include_zero=True):
        # Uniform wall-time axis. Missing/stalled samples become gaps, not a
        # fabricated flat command; the newest sample is at the right edge.
        samples = list(samples)
        points, index = [], -1
        for column in range(columns):
            stamp = now - 10.0 + column * 10.0 / (columns - 1)
            while index + 1 < len(samples) and samples[index + 1][0] <= stamp:
                index += 1
            points.append(samples[index][1] if index >= 0 and stamp - samples[index][0] <= 0.7 else None)
        values = [value for stamp, value in samples if now - 10.0 <= stamp <= now and value is not None]
        if not values:
            return ' ' * columns + ' -- [no samples]'
        low, high = min(values), max(values)
        scale_low, scale_high = (min(0.0, low), max(0.0, high)) if include_zero else (low, high)
        levels = '▁▂▃▄▅▆▇█'
        def level(value):
            if value is None:
                return ' '
            if scale_high - scale_low < 1e-9:
                return '▄'
            return levels[max(0, min(7, round(7 * (value - scale_low) / (scale_high - scale_low))))]
        curve = ''.join(level(value) for value in points)
        current = '--' if points[-1] is None else f'{points[-1]:+.2f}'
        return f'{curve} {current} [{low:+.2f},{high:+.2f}]'

    @staticmethod
    def _fit(text, width):
        """Clip before adding ANSI colors; account for wide terminal characters."""
        text = re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]', '', str(text))
        text = ''.join(' ' if unicodedata.category(c).startswith('C') else c for c in text)
        cells = lambda c: 0 if unicodedata.combining(c) else (
            2 if unicodedata.east_asian_width(c) in ('W', 'F') else 1)
        if sum(cells(c) for c in text) <= width:
            return text + ' ' * (width - sum(cells(c) for c in text))
        result, used = [], 0
        for char in text:
            size = cells(char)
            if used + size > max(0, width - 1):
                break
            result.append(char)
            used += size
        return ''.join(result) + ('…' if width else '') + ' ' * max(0, width - used - 1)

    def _color(self, text, color):
        return self.COLORS[color] + text + self.COLORS['reset']

    def _highlight(self, text):
        def token(match):
            value = match.group()
            if value in ('UNAVAILABLE', 'FAILED', 'ERROR', 'INVALID', 'ABORTED', 'REJECTED', 'TIMEOUT'):
                color = 'error'
            elif value in ('WAITING', 'PENDING', 'CANCELING', 'CANCELED', 'SENDING', 'QUEUED'):
                color = 'warning'
            elif value in ('READY', 'OK', 'APPLIED', 'SUCCEEDED', 'EXECUTING', 'ACCEPTED', 'True'):
                color = 'good'
            elif value in ('IDLE', 'DISABLED', 'UNKNOWN', 'False'):
                color = 'muted'
            else:
                color = 'number'
            return self._color(value, color)
        return self.TOKENS.sub(token, text)

    def render(self, width, height):
        """Build one bounded frame, keeping event rows when space is limited."""
        with self._lock:
            values = {**self._rows, **self._events}
            severities = dict(self._event_severity)
            history = {label: list(samples) for label, samples in self._history.items()}
        width = max(1, min(width - 1, 140))
        height = max(1, height - 1)
        if width < 40 or height < 14:
            lines = [self._color(self._fit('THEMIS | enlarge terminal for table', width), 'heading')]
            for label in ('SHM nav_mode', 'Nav2', 'Last warning', 'Last event'):
                lines.append(self._highlight(self._fit(f'{label}: {values.get(label, "--")}', width)))
            return '\n'.join(lines[:height])

        columns = max(8, min(48, width - 23 - 29))
        for label, samples in history.items():
            values[label] = self._trend(samples, columns, time.monotonic(),
                                        include_zero=label != 'Yaw deg unwrap')

        sections = [(title, [label for label in labels if label in values])
                    for title, labels in self.SECTIONS]
        # Title, table border/header, section rules, bottom border and legend.
        budget = height - 5 - len(sections)
        hidden = 0
        for label in ('Control detail', 'Robot', 'Input age', 'Progress', 'Goal',
                      'Commands', 'Goal UUID', 'Odometry', 'TF', 'Obstacle local', 'MOVETO', 'Control',
                      'Wz deg/s', 'Vy m/s', 'Yaw deg unwrap', 'Vx m/s'):
            if sum(len(labels) for _, labels in sections) <= budget:
                break
            for _, labels in sections:
                if label in labels:
                    labels.remove(label)
                    hidden += 1

        key_width = min(16, width // 3)
        value_width = width - key_width - 7
        border = lambda s: self._color(s, 'border')
        def row(label, value, color=None):
            text = self._fit(value, value_width)
            rendered = self._color(text, color) if color else self._highlight(text)
            return (border('│ ') + self._color(self._fit(label, key_width), 'label') +
                    border(' │ ') + rendered + border(' │'))

        lines = [self._color(self._fit('THEMIS  /  NAVIGATION MANAGER', width), 'heading')]
        lines.append(border('┌' + '─' * (key_width + 2) + '┬' + '─' * (value_width + 2) + '┐'))
        lines.append(row('ITEM', 'CURRENT VALUE / DETAILS', 'muted'))
        for title, labels in sections:
            lines.append(border('├') + self._color(self._fit(' ' + title + ' ', width - 2), 'heading') + border('┤'))
            for label in labels:
                value = values[label]
                color = {'Vx m/s': 'good', 'Vy m/s': 'number',
                         'Yaw deg unwrap': 'warning', 'Wz deg/s': 'heading'}.get(label)
                if label in severities:
                    # Shorten component names only in the display; ROS logs retain them.
                    for original, short in (('navigation_publisher_node', 'NAV'),
                                            ('dynamic_transform_publisher_node', 'TF'),
                                            ('costmap_param_updater', 'COSTMAP'),
                                            ('single_vo_odom', 'ODOM')):
                        value = value.replace('[' + original + ']', '[' + short + ']')
                    color = ('muted' if value == '--' else 'error'
                             if severities[label] in ('error', 'fatal') else 'warning'
                             if label == 'Last warning' else 'label')
                lines.append(row(label, value, color))
        lines.append(border('└' + '─' * (key_width + 2) + '┴' + '─' * (value_width + 2) + '┘'))
        footer = f'Ctrl+C quit | {1 / self.period:g} Hz | green OK / yellow wait / red error'
        if hidden:
            footer = f'Ctrl+C quit | {hidden} rows hidden; enlarge terminal to show all'
        lines.append(self._color(self._fit(footer, width), 'muted'))
        return '\n'.join(lines[:height])

    def start(self):
        if self.enabled:
            sys.stdout.write('\033[?1049h\033[?25l')
            sys.stdout.flush()
            self._thread = threading.Thread(target=self._run, name='navigation-display', daemon=True)
            self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            width, height = shutil.get_terminal_size((100, 30))
            frame = self.render(width, height)
            sys.stdout.write('\033[H' + '\n'.join(s + '\033[K' for s in frame.split('\n')) + '\033[J')
            sys.stdout.flush()
            self._stop.wait(self.period)

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            sys.stdout.write('\033[?25h\033[?1049l')
            sys.stdout.flush()


class DashboardLogger:
    """Keep native ROS file/rosout logs while surfacing the latest event."""

    def __init__(self, logger, dashboard, name):
        self.logger, self.dashboard, self.name = logger, dashboard, name

    def __getattr__(self, name):
        if name not in ('debug', 'info', 'warn', 'warning', 'error', 'fatal'):
            return getattr(self.logger, name)
        severity = 'warning' if name == 'warn' else name

        def log(message, **kwargs):
            self.dashboard.event(self.name, severity, str(message))
            # rclpy associates severity with the source call site.
            if severity == 'debug':
                return self.logger.debug(message, **kwargs)
            if severity == 'info':
                return self.logger.info(message, **kwargs)
            if severity == 'warning':
                return self.logger.warning(message, **kwargs)
            if severity == 'error':
                return self.logger.error(message, **kwargs)
            return self.logger.fatal(message, **kwargs)
        return log


class ManagedNode(Node):
    def __init__(self, name, dashboard):
        super().__init__(name)
        self.dashboard = dashboard
        self._panel_logger = DashboardLogger(super().get_logger(), dashboard, name)

    def get_logger(self):
        return getattr(self, '_panel_logger', None) or super().get_logger()


class NavigationPublisherNode(ManagedNode):
    def __init__(self, dashboard):
        super().__init__('navigation_publisher_node', dashboard)

        # ROS 2 standard simulation clock parameter. TimeSource normally
        # declares it in Node.__init__, so only declare it when absent.
        if not self.has_parameter('use_sim_time'):self.declare_parameter('use_sim_time', False)
        initial_use_sim_time = bool(self.get_parameter('use_sim_time').value)

        self.velocity_suscriber     = self.create_subscription(Twist, '/cmd_vel', self.velocity_callback, 1)
        self.velocity_nav_suscriber = self.create_subscription(Twist, '/apf_cmd_vel', self.apf_velocity_callback, 1)

        self.declare_parameter('target_yaw_topic', '/target_yaw')
        self.declare_parameter('target_yaw_world_frame', 'WORLD')
        self.declare_parameter('target_yaw_default_source_frame', 'MAP')
        self.declare_parameter('cmd_vel_source_frame', 'MAP')
        self.declare_parameter('cmd_vel_target_frame', 'WORLD')
        self.declare_parameter('move_to_world_frame', 'WORLD')

        #1: GENERAL 2: GLOBAL 3: MOVETO
        self.declare_parameter('control_mode', 3)
        self.target_yaw_topic                = self.get_parameter('target_yaw_topic').value
        self.target_yaw_world_frame          = self.get_parameter('target_yaw_world_frame').value
        self.target_yaw_default_source_frame = self.get_parameter('target_yaw_default_source_frame').value
        self.cmd_vel_source_frame            = self.get_parameter('cmd_vel_source_frame').value
        self.cmd_vel_target_frame            = self.get_parameter('cmd_vel_target_frame').value
        self.move_to_world_frame             = self.get_parameter('move_to_world_frame').value.lstrip('/')

        self.control_mode = int(self.get_parameter('control_mode').value)
        if self.control_mode == 1:
            walking_mode = NORMAL
            enable_move_to_server = False
        elif self.control_mode == 2:
            walking_mode = GLOBAL
            enable_move_to_server = False
        else:
            walking_mode = GLOBAL
            enable_move_to_server = True
        target_yaw_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_yaw_subscriber = self.create_subscription(
            Vector3Stamped,
            self.target_yaw_topic,
            self.target_yaw_callback,
            target_yaw_qos)

        self.target_pose_sub = self.create_subscription(PoseStamped, "/target_pose", self.target_pose_callback, 10)
        self.subscription    = self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.status_callback, 10)
        self.odom_sub        = self.create_subscription(Odometry, '/fused_odom', self.odom_callback, 1)

        self.publish_goal        = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.publish_pose        = self.create_publisher(PoseStamped, "/robot_pose", 10)
        self.fake_odom_publisher = self.create_publisher(Odometry, '/fake_odom', 10)
        self.base_odom_publisher = self.create_publisher(Odometry, '/base_odom', 10)

        # goal sending/cancelling
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        #move to action server
        if enable_move_to_server:
            self.move_to_action_server = ActionServer(
                self,
                NavigateToPose,
                '/move_to_pose',
                self.execute_move_to_callback,
                goal_callback=self.move_to_goal_callback,
                cancel_callback=lambda handle: CancelResponse.ACCEPT)
        else:
            self.move_to_action_server = None


        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.navigation_command = {}
        self.gamepad_command = {}
        self.base_state = {}
        try:
            self.navigation_command = MMN.NAVIGATION_COMMAND.get()
            self.gamepad_command    = MM.GAMEPAD_STATE.get()
            self.base_state         = MM.BASE_STATE.get()
        except:
            self.get_logger().warn("MEMORY_ERROR!...")

        self.last_in_avaliable_region = None
        self.goal_pose = None
        self.target_pose = None
        self.pos_threshold = 0.3
        self.yaw_threshold = 0.1
        self.goal_initialized = False
        self.current_goal = None
        self.current_goal_handle = None
        self.odom_data = None
        self.goal_completed = False
        self.navigation_status = 0
        self.global_yaw = None
        self.global_yaw_unwrapped = None
        self.navigation_mode = False
        self.navigation_stand = False
        self._gamepad_stand_latched = False
        self._gamepad_nav_prev = False
        self.target_mode = STAND
        self.walking_mode = walking_mode
        self.mode_state = 'GLOBAL'
        self.V_X_FILTERED = 0.0
        self.V_Y_FILTERED = 0.0
        self.W_FILTERED = 0.0
        self.horizontal_velocity = np.zeros(2)
        self.navigation_yaw_rate = np.zeros(1)
        self.navigation_yaw = np.zeros(1)
        self.move_to_running = False
        self._moveto_mode_latched = False

        self._pending_goal = None
        self._sending_goal = False
        self._goal_generation = 0
        self._goal_phase = 'IDLE'
        self.goal_source = '--'
        self._move_reserved = False
        self._move_context = None
        self._move_future = None
        self._move_observed_walk = False
        self._nav_goal_id = None
        self._request_id = 0
        self._internal_request_id = 0
        self._completed_goal_id = None
        self._canceling_goal_id = None
        self._last_control_state = None
        self._last_enable_readback = None
        self._odom_received_at = None
        self._cmd_received_at = None
        self._yaw_received_at = None
        self._last_robot_pose = '--'

        self.pgm_subscription = self.create_subscription(
            Pose, '/pgm_click_from_screen', self.point_callback, 10)
        
        self.autonomous_goal_subscription = self.create_subscription(
            String, '/autonomous_navigation_goal', self.autonomous_goal_callback, 10)
        
        self.dispatch_timer = self.create_timer(0.1, self.dispatch_goal)
        self.move_timer     = self.create_timer(0.05, self.move_to_tick)
        self.panel_timer    = self.create_timer(0.2, self.update_dashboard)
        self.goal_timer     = self.create_timer(0.10, self.goal_timer_callback)
        self.timer          = self.create_timer(0.10, self.odom_publisher)
        self.memory_timer   = self.create_timer(0.05, self.get_memory)

        clock_source = '/clock (simulation)' if initial_use_sim_time else 'system time'
        self.get_logger().info(
            f'Navigation Publisher Node LAUNCH! clock source: {clock_source}')

    #highest priority for STAND
    def _gamepad_stand_requested(self):
        try:
            return float(self.gamepad_command.get('STAND', [0.0])[0]) == 1.0
        except Exception:
            return False

    #nav mode active from gamepad
    def _gamepad_nav_requested(self):
        try:
            return float(self.gamepad_command.get('NAVIGATION', [0.0])[0]) == 1.0
        except Exception:
            return False


    #nav mode active from shm request
    def _navigation_requested(self):
        try:
            return float(self.navigation_command.get(
                'navigation_mode', [0.0])[0]) == 1.0
        except Exception:
            return False

    #task id request api
    def _navigation_status_requested(self):
        try:
            request_id, status = self.navigation_command['navigation_status']
            return int(status) if request_id == self._request_id else None
        except Exception:
            return None

    def _navigation_control_active(self):
        # Action status is feedback, never permission to control locomotion.
        self.navigation_command = MMN.NAVIGATION_COMMAND.get()
        self.gamepad_command = MM.GAMEPAD_STATE.get()
        return (self._navigation_requested()
                and not self._update_gamepad_navigation_latch()
                and not self.navigation_stand)

    #keep value for gamepad stand, lock the state
    def _update_gamepad_navigation_latch(self):
        stand = self._gamepad_stand_requested()
        nav = self._gamepad_nav_requested()
        nav_requested = self._navigation_requested()

        if stand:
            self._gamepad_stand_latched = True
        elif nav or nav_requested:
            self._gamepad_stand_latched = False

        self._gamepad_nav_prev = nav
        return self._gamepad_stand_latched


    def get_memory(self):
        try:
            self.navigation_command = MMN.NAVIGATION_COMMAND.get()
            self.gamepad_command    = MM.GAMEPAD_STATE.get()
            self.base_state         = MM.BASE_STATE.get()
            control_state = (
                self._navigation_requested(),
                self._gamepad_stand_requested(),
                self._gamepad_nav_requested(),
                self.navigation_mode,
                self.move_to_running,
                self.navigation_stand,
            )
            if self._last_control_state != control_state:
                self._last_control_state = control_state
                self.update_navigation_user_command()
        except Exception as error:
            self.get_logger().error(
                f'Navigation memory/control update failed: {error}', throttle_duration_sec=1.0)


    def _debug_log(self, key, interval_sec, msg):
        # Detailed control decisions share one fixed row; values have dedicated rows.
        if key.startswith('skip_') or key == 'nav_write':
            self.dashboard.update('Control detail', msg)

    # screen A point target
    def target_pose_callback(self, msg):
        need_update = False
        if not self.goal_initialized or self.goal_completed:
            need_update = True
        else:
            dx = msg.pose.position.x - self.current_goal.pose.position.x
            dy = msg.pose.position.y - self.current_goal.pose.position.y
            dist = math.sqrt(dx * dx + dy * dy)

            yaw_new = self.get_yaw_from_quaternion(msg.pose.orientation)
            yaw_current = self.get_yaw_from_quaternion(self.current_goal.pose.orientation)
            yaw_diff = abs(yaw_new - yaw_current)
            if yaw_diff > math.pi: yaw_diff = 2 * math.pi - yaw_diff

            if dist > self.pos_threshold:
                need_update = True

        if need_update:
            if (abs(msg.pose.orientation.x) < 1e-6 and abs(msg.pose.orientation.y) < 1e-6 and
                abs(msg.pose.orientation.z) < 1e-6 and abs(msg.pose.orientation.w - 1.0) < 1e-6):
                robot_position, _ = self.get_robot_pose(
                    from_frame=msg.header.frame_id or 'MAP')
                if robot_position is not None:
                    yaw_to_target = math.atan2(msg.pose.position.y - robot_position[1],
                                             msg.pose.position.x - robot_position[0])
                    q = quaternion_from_euler(0, 0, yaw_to_target)
                    msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q

            self.current_goal = msg
            self.goal_initialized = True
            self.publish_goal.publish(self.current_goal)

            goal_msg = NavigateToPose.Goal()
            goal_msg.pose = msg
            self.queue_goal(goal_msg, '/target_pose')

    #moveto api
    def set_moveto_walking_reference(self, p, a):
        """Set walking reference in moveto mode."""
        data = {
            'horizontal_position': np.array(p),
            'base_yaw':            np.array([a]),
        }
        MM.USER_COMMAND.set(data, opt='update')

    # walk stand api
    def set_locomotion_mode(self, m):
        """Set locomotion mode: standing (0), walking (1)."""
        data = {'locomotion_mode': np.array([m])}
        MM.USER_COMMAND.set(data, opt='update')

    def set_walking_mode(self, m):
        """Set walking mode: normal (0), global (1), moveto (2)."""
        data = {'walking_mode': np.array([m])}
        MM.USER_COMMAND.set(data, opt='update')

    def set_normal_walking_reference(self, v, w):
        """Set walking reference in normal mode."""
        data = {
            'horizontal_velocity': np.array(v),
            'base_yaw_rate':       np.array([w]),
        }
        MM.USER_COMMAND.set(data, opt='update')

    def set_global_walking_reference(self, v, a):
        """Set walking reference in global mode."""
        data = {
            'horizontal_velocity': np.array(v),
            'base_yaw':            np.array([a]),
        }
        MM.USER_COMMAND.set(data, opt='update')

    def _write_stand_command(self):
        """Write one stop command without changing the operator's yaw reference."""
        self.mode_state = 'GLOBAL'
        self.V_X_FILTERED = 0.0
        self.V_Y_FILTERED = 0.0
        self.W_FILTERED = 0.0
        self.horizontal_velocity = np.zeros(2)
        self.navigation_yaw_rate = np.zeros(1)
        MM.USER_COMMAND.set({
            'locomotion_mode': np.array([STAND]),
            'walking_mode': np.array([NORMAL]),
            'horizontal_velocity': np.zeros(2),
            'base_yaw_rate': np.zeros(1),
        }, opt='update')

    #stop navigation and release control
    def _stop_navigation_control(self, reason):
        """Release control once; later ROS callbacks must leave USER_COMMAND alone."""
        owned_control = self.navigation_mode or self.move_to_running
        self.navigation_mode = False
        self.target_mode = STAND
        self.navigation_stand = False
        state = {'navigation_mode': np.array([0.0])}
        # Do not repeatedly write OFF while already idle: another process may
        # have just issued a new explicit enable after our last shared read.
        if owned_control or self._navigation_requested():
            MMN.NAVIGATION_COMMAND.set(state, opt='update')
            detail = (
                f'OFF: {reason} | id={self._request_id} '
                f'| enable readback={getattr(self, "_last_enable_readback", None)}')
            self.dashboard.update('Mode change', detail)
            self.get_logger().info(f'Navigation mode {detail}; status={self.navigation_status}')
        self.navigation_command.update(state)
        self._debug_log('skip_nav_disabled', 1.0, f'Navigation OFF: {reason}')
        self._release_moveto_latch(reason)
        if self._move_context is not None:
            handle = self._move_context[0]
            self.finish_move_to('canceled' if handle.is_cancel_requested else 'abort')
        self.move_to_running = False
        #hand up control
        if owned_control:
            self._write_stand_command()
            self.cancel_current_goal()


    def move_to_goal_callback(self, request):
        if self._move_reserved:
            return GoalResponse.REJECT
        if not self._navigation_control_active():
            self.get_logger().warning(
                'Rejecting MOVETO goal: navigation_mode/status is inactive')
            return GoalResponse.REJECT
        self._move_reserved = True
        return GoalResponse.ACCEPT

    #process moveto
    async def execute_move_to_callback(self, goal_handle):
        """Execute one MOVETO round; success means WALK -> STAND, not arrival."""
        result = NavigateToPose.Result()
        request = copy.deepcopy(goal_handle.request.pose)
        try:
            # STAND may arrive between goal acceptance and execution.
            if not self._navigation_control_active():
                goal_handle.abort()
                return result
            self.navigation_mode = True
            reference = self._move_to_world_reference(request)
            self._move_future = Future()
            # Transform once per round. A retry receives the MAP goal again
            # and resolves a fresh WORLD reference, even for an unchanged goal.
            self._move_context = (goal_handle, request)
            self._move_observed_walk = False
            self.move_to_running = True
            self._moveto_mode_latched = True
            self.mode_state = 'MOVETO'
            position, yaw = reference
            MM.USER_COMMAND.set({
                'locomotion_mode': np.array([WALK]),
                'walking_mode': np.array([MOVETO]),
                'horizontal_position': np.array(position),
                'base_yaw': np.array([yaw]),
                'horizontal_velocity': np.zeros(2),
                'base_yaw_rate': np.zeros(1),
            }, opt='update')
            self.get_logger().info('mode_state: MOVETO')
            await self._move_future
        except Exception as error:
            self.get_logger().error(f'MOVETO failed: {error}')
            if goal_handle.is_active:
                goal_handle.abort()
            self._release_moveto_latch('MOVETO execution failed')
        finally:
            self._move_context = None
            self._move_future = None
            self._move_reserved = False
            self.move_to_running = False
            # Nav2 owns arrival; navigation_mode controls command ownership.
        return result

    #over current moveto callback
    def finish_move_to(self, state):
        handle = self._move_context[0]
        getattr(handle, state)()
        self.get_logger().info(f'MOVETO {state}')
        if state != 'succeed':
            self._release_moveto_latch('MOVETO interrupted')
        # Keep ownership between completed rounds: no ordinary cmd_vel writes.
        if self._move_future is not None and not self._move_future.done():
            self._move_future.set_result(None)
        self._move_context = None

    #get moveto reference
    def _move_to_world_reference(self, request):
        source_frame = request.header.frame_id.lstrip('/')
        if not source_frame:
            raise ValueError('MOVETO goal has no coordinate frame')
        pose = request.pose
        if source_frame != self.move_to_world_frame:
            transform = self.tf_buffer.lookup_transform(
                self.move_to_world_frame, source_frame, Time())
            pose = do_transform_pose(pose, transform)
        return ([pose.position.x, pose.position.y],
                self.get_yaw_from_quaternion(pose.orientation))

    #monitor moveto callback imcompletion
    def move_to_tick(self):
        """Detect round completion from locomotion feedback; Nav2 checks arrival."""
        if self._move_context is None:
            return
        handle, request = self._move_context
        if not self._navigation_control_active():
            self._stop_navigation_control('Navigation control disabled during MOVETO')
            return
        if handle.is_cancel_requested:
            self.finish_move_to('canceled')
            return
        # An initial STAND sample is not completion: first observe execution.
        mode = int(MM.LOCOMOTION_REFERENCE.get()['locomotion_mode'][0])
        if mode == WALK:
            self._move_observed_walk = True
        elif mode == STAND and self._move_observed_walk:
            # Acknowledge standing so the next round can issue a fresh WALK.
            # navigation_mode stays enabled until Nav2 succeeds or is canceled.
            MM.USER_COMMAND.set({
                'locomotion_mode': np.array([STAND]),
                'horizontal_velocity': np.zeros(2),
                'base_yaw_rate': np.zeros(1),
            }, opt='update')
            self.finish_move_to('succeed')
            self.dashboard.update('MOVETO', 'Round complete; awaiting Nav2 check/retry')
            return
        self.dashboard.update('MOVETO', 'Executing one reference; awaiting WALK -> STAND')

    def odom_callback(self, msg):
        self.odom_data = msg
        self._odom_received_at = time.monotonic()


    def goal_response_callback(self, future, goal_id):
        self._sending_goal = False
        try:
            handle = future.result()
        except Exception as error:
            if goal_id == self._nav_goal_id:
                self._apply_goal_status(goal_id, 6)
                self._goal_phase = 'REQUEST FAILED'
            self.get_logger().error(f'Goal request failed UUID={goal_id.hex()}: {error}')
            return
        if goal_id != self._nav_goal_id:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._apply_goal_status(goal_id, 5 if self._canceling_goal_id == goal_id else 6)
            self._goal_phase = 'REJECTED'
            self.get_logger().warning(f'Goal rejected UUID={goal_id.hex()}')
            return
        if bytes(handle.goal_id.uuid) != goal_id:
            self._apply_goal_status(goal_id, 6)
            self.get_logger().error('Goal response UUID does not match the request')
            handle.cancel_goal_async()
            return
        self.current_goal_handle = handle
        self.get_logger().info(f'Goal accepted UUID={goal_id.hex()}')
        # A status update may have arrived before the acceptance response.
        if self.navigation_status == 0:
            self._apply_goal_status(goal_id, 1)
        handle.get_result_async().add_done_callback(
            lambda done, gid=goal_id: self.get_result_callback(done, gid))
        if self._canceling_goal_id == goal_id:
            # STAND/cancel arrived while the acceptance response was in flight.
            self._canceling_goal_id = None
            self.cancel_current_goal()
        elif not self._navigation_control_active():
            # The shared gate may have closed while acceptance was in flight.
            self.get_logger().warning(
                f'Goal accepted but navigation control is OFF; canceling UUID={goal_id.hex()}')
            self.cancel_current_goal()


    def get_result_callback(self, future, goal_id):
        if goal_id != self._nav_goal_id:
            return
        try:
            response = future.result()
            self._apply_goal_status(goal_id, response.status)
            self.current_goal_handle = None
            self._canceling_goal_id = None
            self.get_logger().info(
                f'Goal UUID={goal_id.hex()} result={STATUS_NAMES.get(response.status, response.status)}')
        except Exception as error:
            self.get_logger().error(f'Goal result failed UUID={goal_id.hex()}: {error}')


    def cancel_current_goal(self):
        if self._pending_goal is not None:
            # No action was sent for this request; cancellation is already complete.
            self._pending_goal = None
            self._apply_goal_status(self._nav_goal_id, 5)
            self._nav_goal_id = None
            self._goal_generation += 1
        elif self._sending_goal and self.current_goal_handle is None:
            # Retain the UUID until acceptance, then cancel the returned handle.
            self._canceling_goal_id = self._nav_goal_id
            self._apply_goal_status(self._nav_goal_id, 3)
            return
        handle = self.current_goal_handle
        if handle is None:
            return
        goal_id = bytes(handle.goal_id.uuid)
        if self._canceling_goal_id == goal_id:
            return
        self._canceling_goal_id = goal_id
        handle.cancel_goal_async().add_done_callback(
            lambda done, gid=goal_id: self.cancel_response_callback(done, gid))

    def cancel_response_callback(self, future, goal_id):
        if goal_id != self._nav_goal_id or self._completed_goal_id == goal_id:
            return
        try:
            response = future.result()
            if any(bytes(item.goal_id.uuid) == goal_id for item in response.goals_canceling):
                self._apply_goal_status(goal_id, 3)
            else:
                self._canceling_goal_id = None
                self.get_logger().warning(f'Cancellation not accepted UUID={goal_id.hex()}')
        except Exception as error:
            self._canceling_goal_id = None
            self.get_logger().error(f'Cancellation failed UUID={goal_id.hex()}: {error}')


    def get_yaw_from_quaternion(self, orientation):
        q = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(q)
        return yaw

    def _release_moveto_latch(self, reason):
        if not self._moveto_mode_latched:
            return
        self._moveto_mode_latched = False
        self.mode_state = 'GLOBAL'
        self.get_logger().info(f'{reason}: releasing MOVETO mode')

    def status_callback(self, msg):
        if self._nav_goal_id is None:
            return
        for entry in msg.status_list:
            goal_id = bytes(entry.goal_info.goal_id.uuid)
            if goal_id == self._nav_goal_id:
                self._apply_goal_status(goal_id, entry.status)
                break

    def _apply_goal_status(self, goal_id, status):
        if goal_id != self._nav_goal_id or self._completed_goal_id == goal_id:
            return
        # Do not let delayed ACCEPTED/EXECUTING notifications regress cancellation.
        if status not in (1, 2, 3, 4, 5, 6) or (status < self.navigation_status and status < 4):
            return
        self.navigation_status = status
        self._goal_phase = STATUS_NAMES[status]
        self.goal_completed = status in (4, 5, 6)
        if self.goal_completed:
            self._completed_goal_id = goal_id
        state = {'navigation_status': np.array([self._request_id, status], dtype=np.int64)}
        self.navigation_command.update(state)
        print(state)
        MMN.NAVIGATION_COMMAND.set(state, opt='update')
        self.get_logger().info(f'Goal UUID={goal_id.hex()} status={STATUS_NAMES[status]}')
        if status in (3, 4, 5, 6):
            if status == 4 and self._move_context is not None:
                handle = self._move_context[0]
                self.finish_move_to('canceled' if handle.is_cancel_requested else 'succeed')
            self._stop_navigation_control('Navigation action stopped')
        else:
            self.update_navigation_user_command()


    def update_navigation_user_command(self):
        # Read the gate for every callback, including delayed velocity/yaw/status.
        if not self._navigation_control_active():
            if self._gamepad_stand_requested() or self._gamepad_stand_latched:
                reason = 'STAND requested/latched'
            elif self.navigation_stand:
                reason = 'navigation_stand requested'
            else:
                reason = 'shared navigation_mode read as 0'
            self._stop_navigation_control(reason)
            return

        self.navigation_mode = True
        if self.move_to_running or self._moveto_mode_latched:
            return

        self.target_mode = WALK
        horizontal_velocity = self.horizontal_velocity.copy()
        navigation_yaw_rate = self.navigation_yaw_rate.copy()

        try:
            current_mode = MM.LOCOMOTION_REFERENCE.get()
            if current_mode['locomotion_mode'] == STAND:
                horizontal_velocity = np.zeros(2)
                navigation_yaw_rate = np.zeros(1)
        except Exception:
            pass

        self.V_X_FILTERED = MF.exp_filter(
            self.V_X_FILTERED, horizontal_velocity[0], 0.95)
        self.V_Y_FILTERED = MF.exp_filter(
            self.V_Y_FILTERED, horizontal_velocity[1], 0.90)
        self.W_FILTERED = MF.exp_filter(
            self.W_FILTERED, navigation_yaw_rate[0], 0.90)

        if self.mode_state != 'GLOBAL':
            self.mode_state = 'GLOBAL'
            self.get_logger().info('mode_state: GLOBAL')

        self.set_locomotion_mode(self.target_mode)
        self._debug_log(
            'nav_write', 1.0,
            f'write nav cmd: mode={self.target_mode} walking={self.walking_mode} '
            f'state={self.mode_state} '
            f'vx={self.V_X_FILTERED:.3f} vy={self.V_Y_FILTERED:.3f} '
            f'yaw={self.navigation_yaw[0]:.3f} wz={self.W_FILTERED:.3f}')

        if self.walking_mode == GLOBAL:
            self.set_walking_mode(GLOBAL)
            self.set_global_walking_reference(
                [self.V_X_FILTERED, self.V_Y_FILTERED],
                self.navigation_yaw[0])
        else:
            self.set_walking_mode(NORMAL)
            self.set_normal_walking_reference(
                [self.V_X_FILTERED, self.V_Y_FILTERED],
                self.W_FILTERED)


    def goal_timer_callback(self):
        robot_pos, robot_q  = self.get_robot_pose()
        if robot_pos is not None:
            robot_pose = PoseStamped()
            robot_pose.header.stamp = self.get_clock().now().to_msg()
            robot_pose.header.frame_id = 'MAP'
            
            robot_pose.pose.position.x = robot_pos[0]
            robot_pose.pose.position.y = robot_pos[1]
            robot_pose.pose.position.z = 0.0 
            
            robot_pose.pose.orientation = robot_q 
            self.publish_pose.publish(robot_pose)
            self._last_robot_pose = f'MAP x={robot_pos[0]:.3f} y={robot_pos[1]:.3f}'
        try:
            nav_mode = self.navigation_command['navigation_mode'][0]
            lx = self.gamepad_command['LX'][0]
            ly = self.gamepad_command['LY'][0]
        except:
            return

        if not hasattr(self, '_last_navigation_mode'):
            self._last_navigation_mode = nav_mode

        if self._last_navigation_mode != nav_mode and nav_mode == 0.0:
            self.get_logger().info("Navigation OFF, canceling goal...")
            self.cancel_current_goal()
        self._last_navigation_mode = nav_mode
        
        if nav_mode == 1.0:
            self.update_navigation_user_command()

            fake_odom = Odometry()
            fake_odom.header.stamp = self.get_clock().now().to_msg()
            fake_odom.twist.twist.linear.x = max(0.0, ly * 0.35) 
            fake_odom.twist.twist.linear.y = np.clip(-lx * 0.15, -0.15, 0.15)
            self.fake_odom_publisher.publish(fake_odom)

            joystick_angle = math.atan2(lx, ly)
            in_region = 1.0 if (lx != 0.0 or ly != 0.0) and abs(joystick_angle) <= 2*PI/3 else 0.0
            
            if self.last_in_avaliable_region != in_region:
                MMN.NAVIGATION_COMMAND.set({'in_avaliable_region': np.array([in_region])}, opt='update')
                self.last_in_avaliable_region = in_region


    def velocity_callback(self, msg):
        self._cmd_received_at = time.monotonic()
        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        source_frame = self.cmd_vel_source_frame.lstrip('/')
        target_frame = self.cmd_vel_target_frame.lstrip('/')
        if source_frame and target_frame and source_frame != target_frame:
            try:
                transform = self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    Time(),
                    timeout=Duration(seconds=0.0))
                q = transform.transform.rotation
                _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
                vx_t = math.cos(yaw) * vx - math.sin(yaw) * vy
                vy_t = math.sin(yaw) * vx + math.cos(yaw) * vy
                vx, vy = vx_t, vy_t
            except Exception as ex:
                self.get_logger().warn(
                    f'Cannot transform cmd_vel from {source_frame} to '
                    f'{target_frame}: {ex}')

        self.horizontal_velocity = np.array([vx, vy])
        self.navigation_yaw_rate = np.array([msg.angular.z])
        self._debug_log(
            'cmd_vel', 1.0,
            f'cmd_vel vx={vx:.3f} vy={vy:.3f} wz={msg.angular.z:.3f}')
        update_values = {
            'horizontal_velocity': self.horizontal_velocity,
            'yaw_rate' : self.navigation_yaw_rate
        }
        MMN.NAVIGATION_COMMAND.set(update_values, opt='update')
        self.update_navigation_user_command()

    @staticmethod
    def normalize_yaw(yaw):
        return math.atan2(math.sin(yaw), math.cos(yaw))

    def target_yaw_callback(self, msg):
        """Convert the stamped target yaw into the navigation world frame."""
        yaw_source = float(msg.vector.z)
        if not math.isfinite(yaw_source):
            self.get_logger().warn('Ignoring non-finite target_yaw command.')
            return

        source_frame = msg.header.frame_id.lstrip('/')
        if not source_frame:
            source_frame = self.target_yaw_default_source_frame.lstrip('/')
        world_frame = self.target_yaw_world_frame.lstrip('/')

        yaw_world = yaw_source
        if source_frame != world_frame:
            stamp = Time.from_msg(msg.header.stamp)
            lookup_time = stamp if stamp.nanoseconds != 0 else Time()

            try:
                transform = self.tf_buffer.lookup_transform(
                    world_frame,
                    source_frame,
                    lookup_time,
                    timeout=Duration(seconds=0.0))
            except Exception as stamped_error:
                # MAP<-ODOM normally changes slowly. If the exact control stamp
                # has already fallen outside the TF buffer, the latest transform
                # is safer than discarding the new steering command completely.
                try:
                    transform = self.tf_buffer.lookup_transform(
                        world_frame,
                        source_frame,
                        Time(),
                        timeout=Duration(seconds=0.0))
                except Exception as latest_error:
                    self.get_logger().warn(
                        f'Cannot transform target_yaw from {source_frame} to '
                        f'{world_frame}: {latest_error}; stamped lookup: '
                        f'{stamped_error}')
                    return

            q = transform.transform.rotation
            _, _, yaw_world_from_source = euler_from_quaternion(
                [q.x, q.y, q.z, q.w])
            yaw_world = yaw_world_from_source + yaw_source

        if self.global_yaw_unwrapped is None:
            self.global_yaw_unwrapped = yaw_world
        else:
            delta = math.atan2(
                math.sin(yaw_world - self.global_yaw_unwrapped),
                math.cos(yaw_world - self.global_yaw_unwrapped))
            self.global_yaw_unwrapped += delta

        normalized_yaw = self.normalize_yaw(self.global_yaw_unwrapped)
        self._yaw_received_at = time.monotonic()
        self.global_yaw = normalized_yaw
        self.navigation_yaw = np.array([normalized_yaw])
        self._debug_log(
            'target_yaw', 1.0,
            f'target_yaw={normalized_yaw:.3f} unwrapped={self.global_yaw_unwrapped:.3f}')

        try:
            MMN.NAVIGATION_COMMAND.set({
                'global_yaw': np.array([normalized_yaw])
            }, opt='update')
        except Exception as error:
            self.get_logger().warn(
                f'Failed to write global_yaw to NAVIGATION_COMMAND: {error}')
        self.update_navigation_user_command()

    def apf_velocity_callback(self, msg):
        vx = np.clip(msg.linear.x, -0.35, 0.35)
        vy = np.clip(msg.linear.y, -0.15, 0.15)
        MMN.NAVIGATION_COMMAND.set({'horizontal_velocity_apf': np.array([vx, vy])}, opt='update')

    def odom_publisher(self):
        base_odometry = Odometry()
        base_odometry.twist.twist.linear.x = 0.10
        self.base_odom_publisher.publish(base_odometry)

    def get_robot_pose(self, from_frame='MAP', to_frame='BASE_LINK'):
        try:
            trans = self.tf_buffer.lookup_transform(from_frame, to_frame, rclpy.time.Time(),
                                                  timeout=Duration(seconds=0.0))
            q = trans.transform.rotation
            pos = [trans.transform.translation.x, trans.transform.translation.y]
            _, _, yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
            return pos, q
        except:
            return None, None

    def point_callback(self, msg):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'MAP'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = copy.deepcopy(msg)
        self.current_goal = goal.pose
        self.goal_initialized = True
        self.publish_goal.publish(goal.pose)
        self.queue_goal(goal, '/pgm_click_from_screen')

    def autonomous_goal_callback(self, msg):
        """JSON input; positive IDs identify requests, yaw is in radians.

        SHM navigation_status is [request_id, status], using Nav2 codes 0..6.
        Code 0 means queued/awaiting acceptance; submission failures map to 6.
        Every valid message is a new submission, even if its external ID and
        pose repeat. External IDs are echoed for correlation; an internal UUID
        and generation isolate each execution and its asynchronous callbacks.
        """
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('expected a JSON object')
            request_id = data['id']
            # IDs must fit the signed int64 shared memory block.
            if type(request_id) is not int or not 1 <= request_id <= 2**63 - 1:
                raise ValueError('id must be an integer in [1, 2**63 - 1]')
            frame_id = data['frame_id']
            if not isinstance(frame_id, str) or not frame_id.strip():
                raise ValueError('frame_id must be a nonempty string')
            coordinates = [data[key] for key in ('x', 'y', 'yaw')]
            if any(type(v) not in (int, float) or not math.isfinite(v)
                   for v in coordinates):
                raise ValueError('x, y, yaw must be finite numbers')
            x, y, yaw = map(float, coordinates)
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            self.get_logger().warning(f'Invalid autonomous navigation goal: {error}')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.current_goal = goal.pose
        self.goal_initialized = True
        self.publish_goal.publish(goal.pose)
        self.queue_goal(goal, '/autonomous_navigation_goal', request_id=request_id)

    def queue_goal(self, goal, source, request_id=None):
        # All goal inputs are explicit requests to enter navigation. A currently
        # pressed STAND still wins; a released, previously latched stop does not.
        self.gamepad_command = MM.GAMEPAD_STATE.get()
        if self._gamepad_stand_requested() or self.navigation_stand:
            self.get_logger().warning(f'Ignoring navigation goal from {source}: STAND requested')
            return
        if request_id is None:
            # Legacy topic inputs have no external ID; reserve negative IDs for them.
            self._internal_request_id -= 1
            request_id = self._internal_request_id
        self._request_id = request_id
        self._release_moveto_latch('New navigation goal')
        self._goal_generation += 1
        goal_id = uuid4().bytes
        self._nav_goal_id = goal_id
        self._completed_goal_id = None
        self._canceling_goal_id = None
        self.current_goal_handle = None
        self.goal_completed = False
        self.navigation_status = 0
        state = {
            'navigation_status': np.array([request_id, 0], dtype=np.int64),
            'navigation_mode': np.array([1.0]),
        }
        MMN.NAVIGATION_COMMAND.set(state, opt='update')
        self._last_enable_readback = float(MMN.NAVIGATION_COMMAND.get()['navigation_mode'][0])
        detail = f'Goal enable: write=1 readback={self._last_enable_readback:g} | id={request_id}'
        self.dashboard.update('Mode change', detail)
        if self._last_enable_readback != 1.0:
            self.get_logger().error(f'{detail}; shared navigation mode did not retain the enable')
        self.navigation_command.update(state)
        self.navigation_mode = True
        self._gamepad_stand_latched = False
        # Do not replay the previous task's velocity while Nav2 accepts this one.
        self.horizontal_velocity = np.zeros(2)
        self.navigation_yaw_rate = np.zeros(1)
        self.V_X_FILTERED = self.V_Y_FILTERED = self.W_FILTERED = 0.0
        self._pending_goal = (copy.deepcopy(goal), self._goal_generation, goal_id)
        self.goal_source = source
        self._goal_phase = 'QUEUED'
        self.dashboard.update('Progress', '--')
        self.dashboard.update('Goal UUID', goal_id.hex())
        self.get_logger().info(f'Navigation mode ON; request id={request_id} queued from {source} UUID={goal_id.hex()}')
        self.dispatch_goal()

    def dispatch_goal(self):
        if self._pending_goal is None or self._sending_goal:
            return
        if not self.action_client.server_is_ready():
            return
        goal, generation, goal_id = self._pending_goal
        self._pending_goal = None
        self._sending_goal = True
        try:
            future = self.action_client.send_goal_async(
                goal, goal_uuid=UUID(uuid=list(goal_id)),
                feedback_callback=lambda msg, gen=generation: self.feedback_callback(msg, gen))
            future.add_done_callback(
                lambda done, gid=goal_id: self.goal_response_callback(done, gid))
        except Exception as error:
            self._sending_goal = False
            self._apply_goal_status(goal_id, 6)
            self._goal_phase = 'REQUEST FAILED'
            self.get_logger().error(f'Goal send failed UUID={goal_id.hex()}: {error}')

    def feedback_callback(self, msg, generation):
        if generation != self._goal_generation:
            return
        feedback = msg.feedback
        elapsed = feedback.navigation_time.sec + feedback.navigation_time.nanosec / 1e9
        self.dashboard.update('Progress',
            f'left {feedback.distance_remaining:.2f} m | elapsed {elapsed:.1f} s | '
            f'recoveries {feedback.number_of_recoveries}')

    def update_dashboard(self):
        now = time.monotonic()
        try:
            self.dashboard.sample_commands(MM.USER_COMMAND.get(), now)
        except Exception:
            # A missing SHM read must appear as a gap rather than stale data.
            self.dashboard.sample_commands({}, now)
        def age(stamp):
            return '--' if stamp is None else f'{now-stamp:.2f}s'
        try:
            shm = MMN.NAVIGATION_COMMAND.get()
            raw_mode = float(shm['navigation_mode'][0])
            self.dashboard.update('SHM nav_mode',
                f'navigation_mode={raw_mode:g} | {"ON" if raw_mode == 1.0 else "OFF"}')
        except Exception as error:
            self.dashboard.update('SHM nav_mode', f'ERROR: {error}')
        self.dashboard.update('Control',
            f'{self.mode_state} | '
            f'enabled={self.navigation_mode} | stand latch={self._gamepad_stand_latched}')
        state = 'WAITING SERVER' if self._pending_goal else (
            'SENDING' if self._sending_goal else self._goal_phase)
        self.dashboard.update('Nav2',
            f'{"READY" if self.action_client.server_is_ready() else "UNAVAILABLE"} | '
            f'{state} | id={self._request_id} | source={self.goal_source}')
        if self.current_goal is not None:
            p = self.current_goal.pose.position
            self.dashboard.update('Goal',
                f'{self.current_goal.header.frame_id} x={p.x:.3f} y={p.y:.3f} | '
                f'yaw={self.get_yaw_from_quaternion(self.current_goal.pose.orientation):.3f} rad')
        self.dashboard.update('Robot', self._last_robot_pose)
        self.dashboard.update('Commands',
            f'{self.cmd_vel_target_frame} vx={self.V_X_FILTERED:.3f} vy={self.V_Y_FILTERED:.3f} m/s | '
            f'yaw={self.navigation_yaw[0]:.3f} rad')
        self.dashboard.update('Input age',
            f'cmd_vel={age(self._cmd_received_at)} | yaw={age(self._yaw_received_at)} | '
            f'odom={age(self._odom_received_at)}')
        if not self.move_to_running:
            state = 'HELD' if self._moveto_mode_latched else (
                'IDLE' if self.move_to_action_server else 'DISABLED')
            self.dashboard.update('MOVETO', state)


class SingleVOOdom(ManagedNode):
    def __init__(self, dashboard):
        super().__init__('single_vo_odom', dashboard)

        # ---- parameters ----
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('max_linear_speed', 2.0)     # m/s
        self.declare_parameter('max_angular_speed', 3.14)   # rad/s
        self.declare_parameter('reset_gap_sec', 1.0)
        self.declare_parameter('orthonormalize_every_n', 200)
        self.declare_parameter('base_frame', 'BASE_LINK')
        self.declare_parameter('odom_frame', 'ODOM')
        self.declare_parameter('cam_frame', 'zedxm_camera_link')
        self.declare_parameter('input_topic', '/zedxm/zedxm/odom')
        self.declare_parameter('output_topic', '/fused_odom')

        self.publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.reset_gap = float(self.get_parameter('reset_gap_sec').value)
        self.ortho_n = int(self.get_parameter('orthonormalize_every_n').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.cam_frame = self.get_parameter('cam_frame').value

        # ---- state ----
        self.fused_pose = np.eye(4, dtype=np.float64)
        self.last_cam_pose = None
        self.last_msg_stamp_ns = None
        self.base_to_cam = None  # cached static extrinsics
        self.iter_count = 0
        self._received_at = None
        self._published_at = deque(maxlen=100)
        self._rejected = 0
        self._resets = 0
        self.create_timer(0.2, self.update_dashboard)

        # ---- message buffer (thread-safe) ----
        self._lock = threading.Lock()
        self._latest_msg = None

        # ---- TF ----
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5))
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer, self, spin_thread=False
        )
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ---- I/O ----
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter('input_topic').value,
            self._on_msg,
            sensor_qos,
        )
        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, 10
        )

        self.create_timer(1.0 / self.publish_rate, self._tick)

        self.get_logger().info(
            f'SingleVOOdom: {self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value} @ {self.publish_rate:.1f} Hz'
        )

    # ============================================================
    # Subscription (cheap)
    # ============================================================
    def _on_msg(self, msg):
        with self._lock:
            self._latest_msg = msg
            self._received_at = time.monotonic()

    # ============================================================
    # Math helpers
    # ============================================================
    @staticmethod
    def _mat_from_pose(pose):
        q = pose.orientation
        t = pose.position
        m = np.eye(4, dtype=np.float64)
        m[0:3, 0:3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        m[0:3, 3] = (t.x, t.y, t.z)
        return m

    @staticmethod
    def _mat_from_tf(tf):
        r = tf.rotation
        t = tf.translation
        m = np.eye(4, dtype=np.float64)
        m[0:3, 0:3] = R.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
        m[0:3, 3] = (t.x, t.y, t.z)
        return m

    @staticmethod
    def _fast_inv(T):
        Rt = T[0:3, 0:3].T
        out = np.eye(4, dtype=np.float64)
        out[0:3, 0:3] = Rt
        out[0:3, 3] = -Rt @ T[0:3, 3]
        return out

    @staticmethod
    def _stamp_to_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    @staticmethod
    def _orthonormalize(T):
        """SVD-based re-orthogonalization of the rotation block."""
        U, _, Vt = np.linalg.svd(T[0:3, 0:3])
        Rn = U @ Vt
        if np.linalg.det(Rn) < 0:
            U[:, -1] *= -1
            Rn = U @ Vt
        T[0:3, 0:3] = Rn
        return T

    def _ensure_extrinsics(self):
        """Look up BASE_LINK <- cam_frame once and cache it."""
        if self.base_to_cam is not None:
            return True
        try:
            tf_data = self.tf_buffer.lookup_transform(
                self.base_frame, self.cam_frame, rclpy.time.Time()
            )
            self.base_to_cam = self._mat_from_tf(tf_data.transform)
            self.get_logger().info(f'Cached static extrinsics {self.base_frame} <- {self.cam_frame}')
            return True
        except Exception:
            return False

    # ============================================================
    # Main loop
    # ============================================================
    def _tick(self):
        # Get the latest message
        with self._lock:
            msg = self._latest_msg
            self._latest_msg = None

        if msg is None:
            return

        if not self._ensure_extrinsics():
            return  # TF not ready yet

        stamp = msg.header.stamp
        stamp_ns = self._stamp_to_ns(stamp)
        curr_cam = self._mat_from_pose(msg.pose.pose)

        # First message: just establish reference, no delta yet
        if self.last_cam_pose is None:
            self.last_cam_pose = curr_cam
            self.last_msg_stamp_ns = stamp_ns
            return

        # Time gap
        dt = (stamp_ns - self.last_msg_stamp_ns) * 1e-9
        if dt <= 0:
            return

        # Long gap -> reset reference (source recovered after dropout)
        if dt > self.reset_gap:
            self._resets += 1
            self.get_logger().warn(
                f'gap {dt:.2f}s > {self.reset_gap}s, resetting reference (no delta)'
            )
            self.last_cam_pose = curr_cam
            self.last_msg_stamp_ns = stamp_ns
            return

        # Delta in camera frame, then transform to base frame
        # T_b_c is static, so left and right are the same matrix.
        delta_cam = self._fast_inv(self.last_cam_pose) @ curr_cam
        delta_base = self.base_to_cam @ delta_cam @ self._fast_inv(self.base_to_cam)

        # Sanity: rotation determinant should be ~1
        det = float(np.linalg.det(delta_base[0:3, 0:3]))
        if not (0.99 < det < 1.01):
            self._rejected += 1
            self.get_logger().warn(f'bad rotation det={det:.4f}, advancing reference and skipping')
            self.last_cam_pose = curr_cam
            self.last_msg_stamp_ns = stamp_ns
            return

        # Outlier rejection: impossible speeds
        t_norm = float(np.linalg.norm(delta_base[0:3, 3]))
        r_norm = float(np.linalg.norm(R.from_matrix(delta_base[0:3, 0:3]).as_rotvec()))
        if t_norm > self.max_v * dt or r_norm > self.max_w * dt:
            self._rejected += 1
            self.get_logger().warn(
                f'outlier: dt={dt:.3f}s, |Δt|={t_norm:.3f}m, |Δr|={r_norm:.3f}rad, skipping'
            )
            self.last_cam_pose = curr_cam
            self.last_msg_stamp_ns = stamp_ns
            return

        # Apply delta
        self.fused_pose = self.fused_pose @ delta_base

        # Advance reference
        self.last_cam_pose = curr_cam
        self.last_msg_stamp_ns = stamp_ns

        # Periodic re-orthonormalization
        self.iter_count += 1
        if self.iter_count % self.ortho_n == 0:
            self._orthonormalize(self.fused_pose)

        self._publish(stamp)

    # ============================================================
    # Publishing
    # ============================================================
    def _publish(self, stamp):
        pos = self.fused_pose[0:3, 3]
        quat = R.from_matrix(self.fused_pose[0:3, 0:3]).as_quat()  # [x,y,z,w]

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = float(pos[0])
        tf_msg.transform.translation.y = float(pos[1])
        tf_msg.transform.translation.z = float(pos[2])
        tf_msg.transform.rotation.x = float(quat[0])
        tf_msg.transform.rotation.y = float(quat[1])
        tf_msg.transform.rotation.z = float(quat[2])
        tf_msg.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(pos[0])
        odom.pose.pose.position.y = float(pos[1])
        odom.pose.pose.position.z = float(pos[2])
        odom.pose.pose.orientation.x = float(quat[0])
        odom.pose.pose.orientation.y = float(quat[1])
        odom.pose.pose.orientation.z = float(quat[2])
        odom.pose.pose.orientation.w = float(quat[3])
        self.odom_pub.publish(odom)
        self._published_at.append(time.monotonic())

    def update_dashboard(self):
        now = time.monotonic()
        age = '--' if self._received_at is None else f'{now-self._received_at:.2f}s'
        stamps = [stamp for stamp in self._published_at if now-stamp < 2.0]
        hz = (len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps) > 1 else 0.0
        self.dashboard.update('Odometry',
            f'{hz:.1f} Hz | source age={age} | extrinsics={self.base_to_cam is not None} | '
            f'rejected={self._rejected} resets={self._resets}')


class DynamicTransformPublisherNode(ManagedNode):

    def __init__(self, dashboard):
        super().__init__('dynamic_transform_publisher_node', dashboard)

    # ---------------- TF ----------------
        self.br = TransformBroadcaster(self)

        self.tf_buffer = Buffer(
            cache_time=Duration(seconds=2.0)
        )

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False
        )

        # ---------------- Pre-alloc matrices ----------------
        self._m_world_base = np.eye(4, dtype=np.float64)
        self._m_world_right = np.eye(4, dtype=np.float64)
        self._m_world_left = np.eye(4, dtype=np.float64)

        self._m_base_world = np.eye(4, dtype=np.float64)
        self._m_temp = np.eye(4, dtype=np.float64)

        self._m_mul = np.eye(4, dtype=np.float64)

        self._identity_quat = np.array(
            [0.0, 0.0, 0.0, 1.0],
            dtype=np.float64
        )

        # ---------------- Reuse TF msgs ----------------
        self._tf_msg = TransformStamped()
        self._tf_msg_map = TransformStamped()

        # ---------------- Timing ----------------
        self.last_warn_time = 0

        # 10Hz 频率
        self.timer = self.create_timer(
            0.1,
            self.main_loop
        )

        self.get_logger().info(
            "Optimized TF Publisher started with fix for null rotation."
        )

    # ==========================================================
    # MATRIX TOOLS
    # ==========================================================

    @staticmethod
    def _fill_matrix(matrix, pos, rot_mat):
        matrix.fill(0.0)
        matrix[0:3, 0:3] = rot_mat
        matrix[0:3, 3] = pos
        matrix[3, 3] = 1.0

    @staticmethod
    def _fast_inv_to(src, dst):
        r_t = src[0:3, 0:3].T.copy()
        t = src[0:3, 3].copy()

        dst.fill(0.0)
        dst[0:3, 0:3] = r_t
        dst[0:3, 3] = -r_t @ t
        dst[3, 3] = 1.0

    @staticmethod
    def _fill_tf_to_matrix(t, mat):
        tr = t.transform.translation
        ro = t.transform.rotation

        quat = np.array([ro.x, ro.y, ro.z, ro.w], dtype=np.float64)

        if np.all(quat == 0):
            quat = np.array([0.0, 0.0, 0.0, 1.0])

        mat.fill(0.0)
        mat[0:3, 0:3] = R.from_quat(quat).as_matrix()
        mat[0, 3] = tr.x
        mat[1, 3] = tr.y
        mat[2, 3] = tr.z
        mat[3, 3] = 1.0

    def publish_tf_reuse(self, msg, parent, child, trans, quat):
        now = self.get_clock().now().to_msg()

        msg.header.stamp = now
        msg.header.frame_id = parent
        msg.child_frame_id = child

        msg.transform.translation.x = float(trans[0])
        msg.transform.translation.y = float(trans[1])
        msg.transform.translation.z = float(trans[2])

        msg.transform.rotation.x = float(quat[0])
        msg.transform.rotation.y = float(quat[1])
        msg.transform.rotation.z = float(quat[2])
        msg.transform.rotation.w = float(quat[3])

        self.br.sendTransform(msg)

    # ==========================================================
    # MAIN LOOP
    # ==========================================================

    def main_loop(self):
        try:
            base_data = MM.BASE_STATE.get()
            right_data = MM.RIGHT_FOOT_STATE.get()
            left_data = MM.LEFT_FOOT_STATE.get()

            right_foot_support = right_data['right_foot_contact_state']
            left_foot_support = left_data['left_foot_contact_state']

            self.dashboard.update('TF', 'UPDATING')
            if np.all(base_data['base_rotation_matrix'] == 0):
                self.dashboard.update('TF', 'WAITING: base rotation unavailable')
                return

            self._fill_matrix(
                self._m_world_base,
                base_data['base_position'],
                base_data['base_rotation_matrix']
            )

            self._fill_matrix(
                self._m_world_right,
                right_data['right_foot_position'],
                right_data['right_foot_rotation_matrix']
            )

            self._fill_matrix(
                self._m_world_left,
                left_data['left_foot_position'],
                left_data['left_foot_rotation_matrix']
            )

            self._fast_inv_to(self._m_world_base, self._m_base_world)

            np.matmul(self._m_base_world, self._m_world_right, out=self._m_mul)
            pos_r = self._m_mul[0:3, 3].copy()

            # Left in base
            np.matmul(self._m_base_world, self._m_world_left, out=self._m_mul)
            pos_l = self._m_mul[0:3, 3].copy()

            z_height = 0.0

            if right_foot_support == 1.0:
                z_height = pos_r[2]
            elif left_foot_support == 1.0:
                z_height = pos_l[2]

            centroid_pos = np.array([
                (pos_l[0] + pos_r[0]) * 0.5,
                (pos_l[1] + pos_r[1]) * 0.5,
                z_height
            ])

            self.publish_tf_reuse(
                self._tf_msg,
                "BASE_LINK",
                "centroid",
                centroid_pos,
                self._identity_quat
            )

            try:
                t = self.tf_buffer.lookup_transform(
                    'MAP',
                    'BASE_LINK',
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.0)
                )
            except TransformException:
                self.dashboard.update('TF', 'WAITING: MAP -> BASE_LINK unavailable')
                now_ns = self.get_clock().now().nanoseconds
                if now_ns - self.last_warn_time > 5e9:
                    self.get_logger().warn("TF MAP -> BASE_LINK unavailable")
                    self.last_warn_time = now_ns
                return

            self._fill_tf_to_matrix(t, self._m_temp)

            self._fast_inv_to(self._m_temp, self._m_temp)

            np.matmul(self._m_world_base, self._m_temp, out=self._m_mul)

            res_rot = self._m_mul[0:3, 0:3]

            if np.abs(np.linalg.det(res_rot) - 1.0) < 1e-3:
                trans_wm = self._m_mul[0:3, 3]
                quat_wm = R.from_matrix(res_rot).as_quat()

                self.publish_tf_reuse(
                    self._tf_msg_map,
                    "WORLD",
                    "MAP",
                    trans_wm,
                    quat_wm
                )
                self.dashboard.update('TF', 'WORLD -> MAP OK | BASE_LINK -> centroid OK')
            else:
                self.dashboard.update('TF', 'INVALID: WORLD -> MAP rotation')

        except Exception as e:
            self.dashboard.update('TF', f'ERROR: {e}')
            self.get_logger().error(f"Loop error: {str(e)}")


# class CostmapParamUpdater(ManagedNode):
#     """Update local obstacle bounds; inspect acknowledgements and bound requests."""

#     def __init__(self, dashboard):
#         super().__init__('costmap_param_updater', dashboard)
#         self.tf_buffer = Buffer()
#         self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
#         self.local_client = self.create_client(
#             SetParameters, '/local_costmap/local_costmap/set_parameters')
#         self._pending = None
#         self._sent_at = 0.0
#         self.timer = self.create_timer(0.5, self.update_parameters)
#         self.dashboard.update('Obstacle local', 'WAITING')

#     def update_parameters(self):
#         if self._pending is not None:
#             if time.monotonic() - self._sent_at <= 2.0:
#                 return
#             pending, self._pending = self._pending, None
#             self.local_client.remove_pending_request(pending)
#             pending.cancel()
#             self.dashboard.update('Obstacle local', 'TIMEOUT: parameter acknowledgement')
#             self.get_logger().warning('Local costmap parameter request timed out')
#             return
#         try:
#             transform = self.tf_buffer.lookup_transform('MAP', 'FOOT_L', Time())
#         except TransformException:
#             self.dashboard.update('Obstacle local', 'WAITING: MAP -> FOOT_L unavailable')
#             return
#         if not self.local_client.service_is_ready():
#             self.dashboard.update('Obstacle local', 'WAITING: parameter service unavailable')
#             return
#         z = transform.transform.translation.z
#         if not math.isfinite(z):
#             self.dashboard.update('Obstacle local', 'INVALID: foot height')
#             return
#         minimum, maximum = z + 0.1, z + 2.0
#         request = SetParameters.Request()
#         for name, value in (
#             ('obstacle_layer.min_obstacle_height', minimum),
#             ('obstacle_layer.point_zedxm.min_obstacle_height', minimum),
#             ('obstacle_layer.max_obstacle_height', maximum),
#             ('obstacle_layer.point_zedxm.max_obstacle_height', maximum),
#         ):
#             parameter = Parameter()
#             parameter.name = name
#             parameter.value.type = ParameterType.PARAMETER_DOUBLE
#             parameter.value.double_value = float(value)
#             request.parameters.append(parameter)
#         self._sent_at = time.monotonic()
#         self._pending = self.local_client.call_async(request)
#         self._pending.add_done_callback(
#             lambda done: self.parameters_done(done, minimum, maximum))
#         self.dashboard.update('Obstacle local',
#             f'min={minimum:.3f} max={maximum:.3f} m | PENDING')

#     def parameters_done(self, future, minimum, maximum):
#         if future is not self._pending:
#             return
#         self._pending = None
#         try:
#             results = future.result().results
#             reasons = [result.reason or 'rejected' for result in results if not result.successful]
#             if len(results) != 4:
#                 reasons.append('incomplete response')
#             if reasons:
#                 raise RuntimeError('; '.join(reasons))
#             self.dashboard.update('Obstacle local',
#                 f'min={minimum:.3f} max={maximum:.3f} m | APPLIED')
#         except Exception as error:
#             self.dashboard.update('Obstacle local', f'FAILED: {error}')
#             self.get_logger().warning(f'Local costmap parameter update failed: {error}')
class CostmapParamUpdater(ManagedNode):
    """Update local/global obstacle bounds and inspect acknowledgements."""

    def __init__(self, dashboard):
        super().__init__('costmap_param_updater', dashboard)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=False)

        self.local_client = self.create_client(
            SetParameters, '/local_costmap/local_costmap/set_parameters')
        self.global_client = self.create_client(
            SetParameters, '/global_costmap/global_costmap/set_parameters')

        self._targets = {
            'local': {
                'client': self.local_client,
                'label': 'Obstacle local',
                'pending': None,
                'sent_at': 0.0,
            },
            'global': {
                'client': self.global_client,
                'label': 'Obstacle global',
                'pending': None,
                'sent_at': 0.0,
            },
        }

        for target in self._targets.values():
            self.dashboard.update(target['label'], 'WAITING')

        self.timer = self.create_timer(0.5, self.update_parameters)

    def update_parameters(self):
        available = []
        now = time.monotonic()

        for name, target in self._targets.items():
            pending = target['pending']
            if pending is not None:
                if now - target['sent_at'] > 2.0:
                    # Clear first so cancellation callbacks ignore this request.
                    target['pending'] = None
                    target['client'].remove_pending_request(pending)
                    pending.cancel()
                    self.dashboard.update(
                        target['label'],
                        'TIMEOUT: parameter acknowledgement')
                    self.get_logger().warning(
                        f'{name.capitalize()} costmap parameter request timed out')
                continue

            if not target['client'].service_is_ready():
                self.dashboard.update(
                    target['label'],
                    'WAITING: parameter service unavailable')
                continue

            available.append(name)

        if not available:
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                'MAP', 'FOOT_L', Time())
        except TransformException:
            for name in available:
                self.dashboard.update(
                    self._targets[name]['label'],
                    'WAITING: MAP -> FOOT_L unavailable')
            return

        z = transform.transform.translation.z
        if not math.isfinite(z):
            for name in available:
                self.dashboard.update(
                    self._targets[name]['label'], 'INVALID: foot height')
            return

        minimum, maximum = z + 0.1, z + 2.0

        for name in available:
            target = self._targets[name]
            request = SetParameters.Request()

            for parameter_name, value in (
                ('obstacle_layer.min_obstacle_height', minimum),
                ('obstacle_layer.point_zedxm.min_obstacle_height', minimum),
                ('obstacle_layer.max_obstacle_height', maximum),
                ('obstacle_layer.point_zedxm.max_obstacle_height', maximum),
            ):
                parameter = Parameter()
                parameter.name = parameter_name
                parameter.value.type = ParameterType.PARAMETER_DOUBLE
                parameter.value.double_value = float(value)
                request.parameters.append(parameter)

            try:
                target['sent_at'] = time.monotonic()
                future = target['client'].call_async(request)
                target['pending'] = future
            except Exception as error:
                self.dashboard.update(
                    target['label'], f'FAILED: {error}')
                self.get_logger().warning(
                    f'{name.capitalize()} costmap parameter request failed: '
                    f'{error}')
                continue

            self.dashboard.update(
                target['label'],
                f'min={minimum:.3f} max={maximum:.3f} m | PENDING')

            future.add_done_callback(
                lambda done, target_name=name, low=minimum, high=maximum:
                    self.parameters_done(done, target_name, low, high))

    def parameters_done(self, future, name, minimum, maximum):
        target = self._targets[name]
        if future is not target['pending']:
            return

        target['pending'] = None

        try:
            results = future.result().results
            reasons = [
                result.reason or 'rejected'
                for result in results
                if not result.successful
            ]
            if len(results) != 4:
                reasons.append('incomplete response')
            if reasons:
                raise RuntimeError('; '.join(reasons))

            self.dashboard.update(
                target['label'],
                f'min={minimum:.3f} max={maximum:.3f} m | APPLIED')
        except Exception as error:
            self.dashboard.update(target['label'], f'FAILED: {error}')
            self.get_logger().warning(
                f'{name.capitalize()} costmap parameter update failed: {error}')


class NavigationManager:
    """Own all nodes in one executor; every navigation wait yields to timers."""

    def __init__(self, dashboard):
        self.dashboard = dashboard
        self.executor = SingleThreadedExecutor()
        self.nodes = []
        try:
            for node_type in (NavigationPublisherNode, SingleVOOdom,
                              DynamicTransformPublisherNode, CostmapParamUpdater):
                node = node_type(dashboard)
                self.nodes.append(node)
                self.executor.add_node(node)
        except Exception:
            self.close()
            raise

    def run(self):
        self.dashboard.start()
        self.executor.spin()

    def close(self):
        try:
            self.executor.shutdown()
            for node in reversed(self.nodes):
                node.destroy_node()
            self.nodes.clear()
        finally:
            self.dashboard.close()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-dashboard', action='store_true', help='Use ordinary ROS logs')
    parser.add_argument('--display-hz', type=float, default=5.0,
                        help='Terminal refresh frequency (default: 5 Hz)')
    options, ros_args = parser.parse_known_args(args)
    if not math.isfinite(options.display_hz) or not 0 < options.display_hz <= 30:
        parser.error('--display-hz must be greater than 0 and at most 30')
    dashboard = NavigationDashboard(not options.no_dashboard, options.display_hz)
    if dashboard.enabled:
        # Keep ROS file and /rosout output; only the dashboard owns the terminal.
        ros_args += ['--ros-args', '--disable-stdout-logs']
    rclpy.init(args=ros_args)
    manager = None
    try:
        manager = NavigationManager(dashboard)
        manager.run()
    except KeyboardInterrupt:
        pass
    finally:
        if manager is not None:
            manager.close()
        else:
            dashboard.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
