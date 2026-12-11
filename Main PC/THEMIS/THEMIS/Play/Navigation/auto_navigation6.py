#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""THEMIS V3：反馈驱动的完整自动搬运循环。

本文件是单文件、自包含的 ROS 2 导航/任务状态机。基础航点读取
Beta/settings.conf，自主流程参数读取 auto_navigation6.conf；清箱后的左右手
放置点由实际放箱终点按交互配置的左右外移距离并减箱高生成。

正常循环：
  A最多抓两件；抓到第一件后若连续两轮扫描都没有第二件，则按单件继续。
  1或2件送到B并依次入箱 -> 双手搬箱回A -> 放箱 -> 按实际件数取出
  -> 持物手在放箱终点外移三维点放置 -> 搬空箱回B -> 放箱 -> C打招呼 -> A。

A点完全没有物体时不会发布完成信号，机器人会持续扫描等待物体出现。

流程只依据导航结果、站立状态、视觉目标和双手状态推进。
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
import re
import sys
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Deque, Dict, Optional, Sequence, Set, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseArray
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import Buffer, TransformListener

try:
    import Startup.memory_manager as MM
except ImportError:
    MM = None

try:
    import Play.Navigation.memory_manager as MMN
except ImportError:
    MMN = None


DEFAULT_AUTO_NAV_LOG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "auto_navigation6.log",
)


class FileRosLogger:
    """将ROS日志原样保留到控制台，同时写入本节点的可清空日志文件。"""

    def __init__(self, ros_logger: Any) -> None:
        configured_path = os.environ.get(
            "THEMIS_AUTO_NAV_LOG_PATH", DEFAULT_AUTO_NAV_LOG_PATH)
        self.path = os.path.abspath(configured_path)
        self._ros_logger = ros_logger
        self._lock = threading.RLock()
        self._stream = None
        try:
            parent = os.path.dirname(self.path)
            if parent:
                os.makedirs(parent, exist_ok=True)
            # 每次创建节点都清空上一次运行的内容；line_buffering保证
            # 机器人运行中可以直接打开文件查看最新日志。
            self._stream = open(
                self.path, "w", encoding="utf-8", buffering=1)
        except OSError:
            # 指定路径不可写时仍不阻塞导航节点，退回到/tmp并保留控制台日志。
            self.path = "/tmp/auto_navigation6.log"
            try:
                self._stream = open(
                    self.path, "w", encoding="utf-8", buffering=1)
            except OSError:
                self._stream = None
        self._write_file(
            "START",
            "auto_navigation6 log started; previous file content cleared")

    def _write_file(self, level: str, message: Any) -> None:
        if self._stream is None:
            return
        text = str(message)
        lines = text.splitlines() or [""]
        timestamp = datetime.now().astimezone().isoformat(
            timespec="milliseconds")
        with self._lock:
            try:
                for line in lines:
                    self._stream.write(
                        f"[{timestamp}] [{level}] {line}\n")
                self._stream.flush()
            except OSError:
                # 日志文件故障不能影响导航状态机继续运行。
                pass

    def _emit(self, level: str, message: Any, *args: Any, **kwargs: Any) -> None:
        rendered = str(message)
        if args:
            try:
                rendered = rendered % args
            except (TypeError, ValueError):
                rendered = " ".join([rendered, *(str(arg) for arg in args)])
        self._write_file(level, rendered)
        # Humble按调用位置缓存日志级别，同一行不能交替输出INFO/WARN等。
        # 每个级别使用独立调用位置，并与文件日志使用相同的格式化文本。
        if level == "debug":
            self._ros_logger.debug(rendered, **kwargs)
        elif level == "info":
            self._ros_logger.info(rendered, **kwargs)
        elif level == "warning":
            self._ros_logger.warning(rendered, **kwargs)
        elif level == "error":
            self._ros_logger.error(rendered, **kwargs)
        elif level == "fatal":
            self._ros_logger.fatal(rendered, **kwargs)

    def debug(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self._emit("debug", message, *args, **kwargs)

    def info(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self._emit("info", message, *args, **kwargs)

    def warning(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self._emit("warning", message, *args, **kwargs)

    def warn(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self.warning(message, *args, **kwargs)

    def error(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self._emit("error", message, *args, **kwargs)

    def fatal(self, message: Any, *args: Any, **kwargs: Any) -> None:
        self._emit("fatal", message, *args, **kwargs)

    def close(self) -> None:
        with self._lock:
            if self._stream is not None:
                try:
                    self._stream.flush()
                    self._stream.close()
                except OSError:
                    pass
                finally:
                    self._stream = None

    def __getattr__(self, name: str) -> Any:
        # 其余RcutilsLogger属性继续透传，避免影响Node的正常使用。
        return getattr(self._ros_logger, name)


DEFAULT_SETTINGS_PATH = "/home/themis/THEMIS/THEMIS/Beta/settings.conf"
DEFAULT_AUTO_SETTINGS_PATH = "/home/themis/THEMIS/THEMIS/Play/Navigation/auto_navigation6.conf"

# 物体数量只从 settings_path（默认为 Beta/settings.conf）读取；
# 不保留代码内默认值，避免缺少配置时悄悄按1件运行。

# 相机前缀的代码内默认配置：auto_navigation6.conf中的
# CAMERA_TOPIC_PREFIX优先；这里只在两个配置文件都没有该配置时使用。
CAMERA_TOPIC_PREFIX: str = "/zed2i/zed2i"

MAP_FRAME = "MAP"
BASE_FRAME = "BASE_LINK"
# 手动XM放箱入口；由UI发布真实像素。
BOX_PLACE_COMMAND_TOPIC = "/box_coordinates_zedxm"
# 自主流程放箱触发入口：Point格式与手动XM点击一致；x/y/z仅作触发信号。
BOX_PLACE_AUTO_COMMAND_TOPIC = "/box_coordinates_zedxm_auto"
# 自主放箱真正使用的BASE_LINK三维中心话题。
BOX_PLACE_AUTO_CENTER_TOPIC = "/box_place_auto_center_base_3d"
# 自主放箱箱体中心调试话题，与三维中心坐标相同。
BOX_PLACE_AUTO_TARGET_BASE_TOPIC = "/box_place_auto_target_base_3d"
BOX_PICK_LOCKED_CENTER_TOPIC = "/box_pick_locked_center_base"
BOX_PLACE_AUTO_FORWARD_DEFAULT_M = 0.40
BOX_PLACE_AUTO_BACKOFF_DEFAULT_M = 0.05
BOX_TARGET_MAP_TOPIC = "/box_target_map_3d"
# A点初始抓取：同一导航档位连续两次不可达后，向目标物再靠近一档。
A_PICK_REPOSITION_AFTER_UNREACHABLES = 2
A_PICK_REPOSITION_OFFSETS_M = (0.15, 0.10)
# 箱体抓取连续多少次不可达后，按箱体交互中心只调整导航点左右分量；
# auto_navigation6.conf 可覆盖这个默认值。
BOX_PICK_REPOSITION_AFTER_UNREACHABLES = 5
BOX_TARGET_MAP_MAX_AGE_S = 2.0
# 搬箱收到3_3后，若箱体检测中心仍在BASE_LINK身体中心5mm内，判定未搬起。
BOX_PICK_VERIFY_BODY_RADIUS_M = 0.005
BOX_PICK_VERIFY_WAIT_S = 1.0

# 导航完成且确认站立后，首次抓取指令前留出的稳定时间。
PICK_SETTLE_AFTER_STANDING_S = 1.0
# 双手持箱条件成立后，先保持稳定，再发布放箱目标和grip=11。
BOX_PLACE_READY_WAIT_S = 1.0
# 自主放箱收到新鲜不可达后，下一次三维中心/Point触发至少延迟1秒。
BOX_PLACE_RETRY_DELAY_S = 1.0
AUTONOMOUS_TASK_HEARTBEAT_TOPIC = "/autonomous_task_heartbeat"
AUTONOMOUS_TASK_HEARTBEAT_PERIOD_S = 0.5
# 面向头部节点的状态快照只读话题。它们可以重复发布，不会重复触发
# 机械臂动作；真实 /grip_command 仍然只在状态机需要时发送一次。
AUTONOMOUS_TASK_STATE_REPUBLISH_PERIOD_S = 0.2
AUTONOMOUS_CURRENT_GRIP_TOPIC = "/autonomous_current_grip_command"
HOLDING_STATE_HISTORY_TOPIC = "/manipulation_holding_state_history"
# 每只手最多保留并打印最近10个压缩后的状态节点。
HAND_STATE_HISTORY_MAX_NODES = 10
# 旧配置计数话题仅为兼容保留；运行期间不再触发配置文件重读。
CONFIG_UPDATE_COUNT_TOPIC = "/config_update_count"
# command_manager.py发布的A/B/C导航配置快照。
AUTONOMOUS_NAVIGATION_CONFIG_TOPIC = "/autonomous_navigation_config"
# 自主状态机只向该String话题发布导航命令；导航节点负责转换并执行。
# data为JSON：{"id":1,"frame_id":"MAP","x":...,"y":...,"yaw":...}
AUTONOMOUS_NAVIGATION_GOAL_TOPIC = "/autonomous_navigation_goal"
AUTONOMOUS_NAVIGATION_GOAL_REPUBLISH_PERIOD_S = 1.0
# 外部任务运行闸门：1=允许当前导航命令，0=暂停当前导航命令。
TASKRUN_TOPIC = "/taskrun"
# 本轮任务要求从箱内取出的物体总数；使用瞬态话题，晚启动的判定节点也能收到。
BOX_MOVE_TASK_OBJECT_COUNT_TOPIC = "/box_move_task_object_count"


class TaskState(str, Enum):
    IDLE = "IDLE"
    NAV_TO_A = "NAV_TO_A"
    PICK_OBJECT_1 = "PICK_OBJECT_1"
    PICK_OBJECT_2 = "PICK_OBJECT_2"
    NAV_TO_B = "NAV_TO_B"
    PLACE_OBJECT_1 = "PLACE_OBJECT_1"
    PLACE_OBJECT_2 = "PLACE_OBJECT_2"
    BOX_PICK_FULL = "BOX_PICK_FULL"
    NAV_TO_BOX_REPOSITION = "NAV_TO_BOX_REPOSITION"
    BOX_PICK_VERIFY = "BOX_PICK_VERIFY"
    NAV_TO_A_WITH_BOX = "NAV_TO_A_WITH_BOX"
    BOX_PLACE_A = "BOX_PLACE_A"
    UNLOAD_OBJECT_1 = "UNLOAD_OBJECT_1"
    UNLOAD_OBJECT_2 = "UNLOAD_OBJECT_2"
    LEFT_HAND_PLACE = "LEFT_HAND_PLACE"
    RIGHT_HAND_PLACE = "RIGHT_HAND_PLACE"
    BOX_PICK_EMPTY = "BOX_PICK_EMPTY"
    NAV_TO_B_WITH_BOX = "NAV_TO_B_WITH_BOX"
    BOX_PLACE_B = "BOX_PLACE_B"
    NAV_TO_C = "NAV_TO_C"
    HELLO = "HELLO"
    RESET = "RESET"


@dataclass(frozen=True)
class StateDefinition:
    phase: str
    task_status: int
    entry_condition: str
    action: str
    success_condition: str
    failure_action: str


STATE_DEFINITIONS: Dict[TaskState, StateDefinition] = {
    TaskState.IDLE: StateDefinition(
        "IDLE", 1, "节点启动", "立即进入A点导航",
        "A点目标已发布", "继续尝试发送导航目标"),
    TaskState.NAV_TO_A: StateDefinition(
        "PICK", 1, "新循环或A点目标更新", "发送当前代际A点Nav2目标",
        "当前导航ID成功且机器人站立", "重新发送当前导航目标"),
    TaskState.PICK_OBJECT_1: StateDefinition(
        "PICK", 0, "A点站立且双手空闲", "视觉目标新鲜后发送grip=2",
        "命令后恰好一手持物",
        "前一档位连续两次不可达后向目标物重导航，否则发送grip=0→2重选"),
    TaskState.PICK_OBJECT_2: StateDefinition(
        "PICK", 0, "恰好一手持物", "锁定另一空闲手并抓第二件",
        "双手均持物，或两轮扫描确认仅一件",
        "保留第一件；前一档位连续两次不可达后向目标物重导航，否则重选"),
    TaskState.NAV_TO_B: StateDefinition(
        "PLACE", 2, "手中持有本轮1或2件物体", "携实际物体导航B",
        "导航成功、站立且实际物体仍被手持", "恢复持物上下文"),
    TaskState.PLACE_OBJECT_1: StateDefinition(
        "PLACE", 0, "B点站立且持有本轮物体", "发送grip=3放第一件",
        "单件时双手释放；双件时一手释放",
        "前两次状态6等待更换放置候选；第3次切入箱体左右重定位"),
    TaskState.PLACE_OBJECT_2: StateDefinition(
        "PLACE", 0, "一手空闲、一手持物", "剩余持物手发送grip=3",
        "双手空闲", "前两次状态6等待更换放置候选；第3次切入箱体左右重定位"),
    TaskState.BOX_PICK_FULL: StateDefinition(
        "BOX_PICK", 0, "本轮1或2件已入箱且双手空闲", "发送grip=10并视觉识别箱体",
        "命令后双手均为3", "达到配置的状态6阈值前重发grip=0→10，达到阈值后按箱体中心左右重定位"),
    TaskState.NAV_TO_BOX_REPOSITION: StateDefinition(
        "BOX_PICK", 1, "箱体相关交互达到不可达阈值", "按箱体中心只调整左右后发送Nav2目标",
        "导航成功且机器人站立", "重新发送当前箱体左右重定位目标"),
    TaskState.BOX_PICK_VERIFY: StateDefinition(
        "BOX_PICK", 0, "收到3_3后确认箱体是否仍在身体中心附近", "低头检测箱体中心",
        "未检测到身体中心附近箱体，继续携箱导航", "发布/current_task_status=0并等待双手回到1_1"),
    TaskState.NAV_TO_A_WITH_BOX: StateDefinition(
        "BOX_PLACE", 2, "双手确认持满箱", "携满箱导航A",
        "导航成功、站立且双手持续持箱", "掉箱立即恢复"),
    TaskState.BOX_PLACE_A: StateDefinition(
        "BOX_PLACE", 0, "A点站立且双手持箱", "发送grip=11",
        "命令后双手空闲", "保持当前阶段"),
    TaskState.UNLOAD_OBJECT_1: StateDefinition(
        "PICK", 0, "箱在A且双手空闲", "视觉选择箱内第一件并grip=2",
        "单件时直接动态放置；双件时继续取第二件",
        "前两次状态6重选箱内目标；第3次切入箱体左右重定位"),
    TaskState.UNLOAD_OBJECT_2: StateDefinition(
        "PICK", 0, "一手已从箱内取物", "另一只手抓第二件",
        "命令后双手均持物", "前两次状态6重选箱内目标；第3次切入箱体左右重定位"),
    TaskState.LEFT_HAND_PLACE: StateDefinition(
        "PLACE", 0, "左手持物", "使用箱体外扩OBB左侧短边中点放置",
        "左手空闲且右手仍持物", "保持当前阶段"),
    TaskState.RIGHT_HAND_PLACE: StateDefinition(
        "PLACE", 0, "右手持物", "使用箱体外扩OBB右侧短边中点放置",
        "双手空闲", "保持当前阶段"),
    TaskState.BOX_PICK_EMPTY: StateDefinition(
        "BOX_PICK", 0, "物体已动态放到箱外且双手空闲", "发送grip=10抓空箱",
        "命令后双手均为3", "达到配置的状态6阈值前重发grip=0→10，达到阈值后按箱体中心左右重定位"),
    TaskState.NAV_TO_B_WITH_BOX: StateDefinition(
        "BOX_PLACE", 2, "双手确认持空箱", "携空箱导航B",
        "导航成功、站立且双手持续持箱", "掉箱立即恢复"),
    TaskState.BOX_PLACE_B: StateDefinition(
        "BOX_PLACE", 0, "B点站立且双手持箱", "发送grip=11",
        "命令后双手空闲", "保持当前阶段"),
    TaskState.NAV_TO_C: StateDefinition(
        "HELLO", 2, "空箱已放回且双手空闲", "导航C",
        "导航成功且机器人站立", "发布新ID后重发"),
    TaskState.HELLO: StateDefinition(
        "HELLO", 0, "C点站立且双手空闲", "发送grip=4",
        "命令后的手状态反馈进入完成态7", "grip=0后重发"),
    TaskState.RESET: StateDefinition(
        "IDLE", 1, "HELLO已反馈完成", "grip=0并清理循环上下文",
        "清理后立即开始下一轮", "保持当前物理状态"),
}


NOMINAL_SEQUENCE: Tuple[TaskState, ...] = (
    TaskState.IDLE,
    TaskState.NAV_TO_A,
    TaskState.PICK_OBJECT_1,
    TaskState.PICK_OBJECT_2,
    TaskState.NAV_TO_B,
    TaskState.PLACE_OBJECT_1,
    TaskState.PLACE_OBJECT_2,
    TaskState.BOX_PICK_FULL,
    TaskState.NAV_TO_A_WITH_BOX,
    TaskState.BOX_PLACE_A,
    TaskState.UNLOAD_OBJECT_1,
    TaskState.UNLOAD_OBJECT_2,
    TaskState.LEFT_HAND_PLACE,
    TaskState.RIGHT_HAND_PLACE,
    TaskState.BOX_PICK_EMPTY,
    TaskState.NAV_TO_B_WITH_BOX,
    TaskState.BOX_PLACE_B,
    TaskState.NAV_TO_C,
    TaskState.HELLO,
    TaskState.RESET,
    TaskState.NAV_TO_A,
)


HAND_WORKSPACES = {
    "left": {
        "x": (-0.6618, 0.6448),
        "y": (-0.2774, 0.7272),
        "z": (-0.7274, 0.6481),
    },
    "right": {
        "x": (-0.6635, 0.6434),
        "y": (-0.7268, 0.2776),
        "z": (-0.7243, 0.6507),
    },
}


def read_settings(path: str) -> Dict[str, str]:
    values: Dict[str, str] = {}
    with open(path, "r", encoding="utf-8") as stream:
        for raw_line in stream:
            line = raw_line.split("#", 1)[0].strip()
            if not line:
                continue
            if "=" in line:
                key, value = line.split("=", 1)
            elif line.split(":", 1)[0].strip().lower() == "camera_topic_prefix":
                # 兼容 interaction.yaml 风格的相机配置行，便于手工复制：
                # camera_topic_prefix: '/zed2i/zed2i'
                key, value = line.split(":", 1)
                key = "CAMERA_TOPIC_PREFIX"
            else:
                continue
            values[key.strip()] = value.strip().strip('"').strip("'")
    return values


def camera_profile_from_prefix(prefix: str) -> Dict[str, str]:
    """按项目统一规则推导头部/胸部相机话题和TF坐标系。"""
    normalized = str(prefix).strip().rstrip("/")
    if normalized == "/zed2i/zed2i":
        head_frame = "zed2i_left_camera_optical_frame"
        chest_prefix = "/zedxm/zedxm"
        chest_frame = "zedxm_left_camera_optical_frame"
    elif normalized == "/zed_multi/zed_head":
        head_frame = "zed_head_left_camera_optical_frame"
        chest_prefix = "/zed_multi/zed_body"
        chest_frame = "zed_body_left_camera_optical_frame"
    else:
        raise ValueError(
            "不支持camera_topic_prefix=" + repr(normalized) +
            "；仅支持 /zed2i/zed2i 或 /zed_multi/zed_head")
    return {
        "topic_prefix": normalized,
        "head_frame": head_frame,
        "chest_prefix": chest_prefix,
        "chest_frame": chest_frame,
        "head_rgb_topic": normalized + "/rgb/color/rect/image/compressed",
        "head_camera_info_topic": normalized + "/rgb/color/rect/camera_info",
        "head_point_cloud_topic": normalized + "/point_cloud/cloud_registered",
        "chest_rgb_topic": chest_prefix + "/rgb/color/rect/image/compressed",
        "chest_camera_info_topic": chest_prefix + "/rgb/color/rect/camera_info",
        "chest_point_cloud_topic": chest_prefix + "/point_cloud/cloud_registered",
    }


def settings_float(
    values: Dict[str, str], key: str, default: float
) -> float:
    try:
        return float(values.get(key, default))
    except (TypeError, ValueError):
        return float(default)


def settings_int(values: Dict[str, str], key: str, default: int) -> int:
    try:
        return int(values.get(key, default))
    except (TypeError, ValueError):
        return int(default)


def settings_vector(
    values: Dict[str, str], key: str, size: int,
    default: Sequence[float],
) -> Tuple[float, ...]:
    try:
        result = tuple(float(value) for value in values[key].split())
    except (KeyError, ValueError):
        result = ()
    if len(result) != size:
        return tuple(float(value) for value in default)
    return result


def load_settings_config(
    settings_path: str,
    auto_settings_path: str = DEFAULT_AUTO_SETTINGS_PATH,
) -> Dict[str, Any]:
    # 基础settings先读，自主流程配置后读；OBJECT_COUNT始终固定取基础settings，
    # 防止auto_navigation6.conf中的同名键覆盖 Beta/settings.conf。
    settings_values = read_settings(settings_path)
    values = dict(settings_values)
    values.update(read_settings(auto_settings_path))
    object_count_text = settings_values.get("OBJECT_COUNT")
    if object_count_text is None:
        raise ValueError(
            f"{settings_path}缺少OBJECT_COUNT配置；请在Beta/settings.conf中设置1或2")
    try:
        object_count = int(object_count_text)
    except (TypeError, ValueError):
        raise ValueError(
            f"{settings_path}中的OBJECT_COUNT必须是整数1或2") from None
    camera = camera_profile_from_prefix(
        values.get("CAMERA_TOPIC_PREFIX", CAMERA_TOPIC_PREFIX))
    defaults = {
        "A_POINT": (0.39, -2.15, -1.57),
        "B_POINT": (0.024, 1.470, 1.57),
        "C_POINT": (1.051, 0.0, 0.0),
    }
    waypoints: Dict[str, Dict[str, float]] = {}
    waypoint_ids: Dict[str, int] = {}
    for name, fallback in defaults.items():
        x, y, yaw = settings_vector(values, name, 3, fallback)
        waypoints[name] = {"x": x, "y": y, "yaw": yaw}
        waypoint_ids[name] = settings_int(values, f"{name}_ID", 0)
    a_forward, a_left = settings_vector(
        values, "A_POINT_OFFSET", 2, (0.0, 0.0))
    b_forward, b_left = settings_vector(
        values, "B_POINT_OFFSET", 2, (0.0, 0.0))
    return {
        "frames": {
            "map": MAP_FRAME,
            "base": BASE_FRAME,
            "camera": camera["head_frame"],
            "chest_camera": camera["chest_frame"],
        },
        "camera": camera,
        "navigation": {
            "waypoints": waypoints,
            "waypoint_ids": waypoint_ids,
            "offsets": {
                "A_POINT": {"forward": a_forward, "left": a_left},
                "B_POINT": {"forward": b_forward, "left": b_left},
                "C_POINT": {"forward": 0.0, "left": 0.0},
            },
            "target_nav_offset_m": settings_float(
                values, "TARGET_NAV_OFFSET", 0.20),
            "goal_retarget_deadband_m": settings_float(
                values, "GOAL_RETARGET_DEADBAND", 0.10),
            "target_position_deadband_m": settings_float(
                values, "TARGET_POSITION_DEADBAND", 0.20),
            "unload_pick_reposition_failures": settings_int(
                values, "UNLOAD_PICK_REPOSITION_FAILURES", 3),
            "object_place_reposition_failures": settings_int(
                values, "OBJECT_PLACE_REPOSITION_FAILURES", 3),
            "box_place_max_unreachable": settings_int(
                values, "BOX_PLACE_MAX_UNREACHABLE", 5),
            "box_place_republish_interval_s": settings_float(
                values, "BOX_PLACE_REPUBLISH_INTERVAL", 1.0),
            "box_place_retry_delay_s": settings_float(
                values, "BOX_PLACE_RETRY_DELAY", BOX_PLACE_RETRY_DELAY_S),
            "box_place_auto_forward_m": settings_float(
                values, "BOX_PLACE_AUTO_FORWARD_M",
                BOX_PLACE_AUTO_FORWARD_DEFAULT_M),
            "box_place_auto_backoff_m": settings_float(
                values, "BOX_PLACE_AUTO_BACKOFF_M",
                BOX_PLACE_AUTO_BACKOFF_DEFAULT_M),
            "box_pick_reposition_failures": settings_int(
                values, "BOX_PICK_REPOSITION_FAILURES",
                BOX_PICK_REPOSITION_AFTER_UNREACHABLES),
        },
        "task": {
            "required_object_count": object_count,
            # 目标数量为2时，抓到1件且两轮扫描为空允许按单件完成本轮；
            # 目标数量为1时，第一件成功后直接去B，不进入第二件状态。
            "allow_partial_load": object_count == 2,
            "target_fresh_s": settings_float(values, "TARGET_FRESH_S", 1.0),
            "place_elevation_m": 0.07,
        },
    }


def point_in_hand_workspace(hand: str, point: Sequence[float]) -> bool:
    bounds = HAND_WORKSPACES[hand]
    return all(
        bounds[axis][0] <= float(point[index]) <= bounds[axis][1]
        for index, axis in enumerate(("x", "y", "z"))
    )


def validate_config(config: Dict[str, Any]) -> None:
    frames = config.get("frames", {})
    for key in ("map", "base", "camera", "chest_camera"):
        if not str(frames.get(key, "")).strip():
            raise ValueError(f"frames.{key}不能为空")
    camera = config.get("camera", {})
    if camera.get("topic_prefix") not in (
        "/zed2i/zed2i", "/zed_multi/zed_head"):
        raise ValueError("camera.topic_prefix不是支持的相机命名空间")

    navigation = config.get("navigation", {})
    waypoints = navigation.get("waypoints", {})
    for name in ("A_POINT", "B_POINT", "C_POINT"):
        point = waypoints.get(name)
        if not isinstance(point, dict):
            raise ValueError(f"缺少navigation.waypoints.{name}")
        for field in ("x", "y", "yaw"):
            value = point.get(field)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name}.{field}必须是有限数值")
    for key in (
        "target_nav_offset_m",
        "goal_retarget_deadband_m",
        "target_position_deadband_m",
        "box_place_republish_interval_s",
        "box_place_retry_delay_s",
        "box_place_auto_forward_m",
        "box_place_auto_backoff_m",
    ):
        value = navigation.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"navigation.{key}必须是有限数值")
        if float(value) < 0.0:
            raise ValueError(f"navigation.{key}不能为负")
    place_max_unreachable = navigation.get("box_place_max_unreachable")
    if not isinstance(place_max_unreachable, int) or place_max_unreachable < 1:
        raise ValueError("navigation.box_place_max_unreachable必须是正整数")
    for key, label in (
        ("unload_pick_reposition_failures", "navigation.unload_pick_reposition_failures"),
        ("object_place_reposition_failures", "navigation.object_place_reposition_failures"),
        ("box_pick_reposition_failures", "navigation.box_pick_reposition_failures"),
    ):
        value = navigation.get(key)
        if not isinstance(value, int) or value < 1:
            raise ValueError(f"{label}必须是正整数")
    task = config.get("task", {})
    required_object_count = task.get("required_object_count")
    if (
        not isinstance(required_object_count, int)
        or required_object_count not in (1, 2)
    ):
        raise ValueError(
            "task.required_object_count必须是1或2；"
            "由settings_path（默认为Beta/settings.conf）的OBJECT_COUNT设置")
    if not isinstance(task.get("allow_partial_load"), bool):
        raise ValueError("task.allow_partial_load必须是布尔值")
    for key in (
        "target_fresh_s",
        "place_elevation_m",
    ):
        value = task.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"task.{key}必须是有限数值")
        if float(value) < 0.0:
            raise ValueError(f"task.{key}不能为负")
def quaternion_rotate(
    quaternion: Sequence[float], vector: Sequence[float]
) -> Tuple[float, float, float]:
    """用(x,y,z,w)四元数旋转三维向量。"""
    qx, qy, qz, qw = (float(value) for value in quaternion)
    vx, vy, vz = (float(value) for value in vector)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


class AutoNavigationV3(Node):
    """V3顶层任务状态机；所有状态转移都只在本类中发生。"""

    NAVIGATION_STATES: Set[TaskState] = {
        TaskState.NAV_TO_A,
        TaskState.NAV_TO_B,
        TaskState.NAV_TO_BOX_REPOSITION,
        TaskState.NAV_TO_A_WITH_BOX,
        TaskState.NAV_TO_B_WITH_BOX,
        TaskState.NAV_TO_C,
    }
    PICK_STATES: Set[TaskState] = {
        TaskState.PICK_OBJECT_1,
        TaskState.PICK_OBJECT_2,
        TaskState.UNLOAD_OBJECT_1,
        TaskState.UNLOAD_OBJECT_2,
    }
    PLACE_STATES: Set[TaskState] = {
        TaskState.PLACE_OBJECT_1,
        TaskState.PLACE_OBJECT_2,
    }
    BOX_PICK_STATES: Set[TaskState] = {
        TaskState.BOX_PICK_FULL,
        TaskState.BOX_PICK_EMPTY,
    }
    BOX_PLACE_STATES: Set[TaskState] = {
        TaskState.BOX_PLACE_A,
        TaskState.BOX_PLACE_B,
    }
    DYNAMIC_PLACE_STATES: Set[TaskState] = {
        TaskState.LEFT_HAND_PLACE,
        TaskState.RIGHT_HAND_PLACE,
    }
    BOX_ALIGNMENT_RESUME_STATES: Set[TaskState] = (
        BOX_PICK_STATES | PICK_STATES | PLACE_STATES | DYNAMIC_PLACE_STATES
    )

    def get_logger(self) -> Any:
        # Node.__init__期间文件日志代理尚未建立，回退到原始RcutilsLogger；
        # 节点启动后所有已有的self.get_logger()调用都会同时写文件。
        file_logger = getattr(self, "_file_logger", None)
        return file_logger if file_logger is not None else super().get_logger()

    def __init__(self) -> None:
        super().__init__("auto_navigation_v3")
        self._file_logger = FileRosLogger(super().get_logger())
        self.get_logger().info(
            f"本次运行日志文件: {self._file_logger.path}")
        self._lock = threading.RLock()
        # 顶层状态机的订阅、导航回执和定时器必须串行执行。此前使用
        # ReentrantCallbackGroup时，双手反馈和watchdog会同时驱动同一状态，
        # 导致BOX_PLACE_A清箱分支被并发覆盖为NAV_TO_C。
        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        settings_default = os.environ.get(
            "THEMIS_SETTINGS_CONF",
            DEFAULT_SETTINGS_PATH,
        )
        self.declare_parameter("settings_path", settings_default)
        self.settings_path = str(self.get_parameter("settings_path").value)
        auto_settings_default = os.environ.get(
            "THEMIS_AUTO_NAV_CONF",
            DEFAULT_AUTO_SETTINGS_PATH,
        )
        self.declare_parameter("auto_settings_path", auto_settings_default)
        self.auto_settings_path = str(
            self.get_parameter("auto_settings_path").value)
        self.config = load_settings_config(
            self.settings_path, self.auto_settings_path)
        validate_config(self.config)

        self.frames = self.config["frames"]
        self.camera = self.config["camera"]
        self.nav_cfg = self.config["navigation"]
        self.task_cfg = self.config["task"]
        self.waypoints = self.nav_cfg["waypoints"]
        self.waypoint_ids = self.nav_cfg.get("waypoint_ids", {})
        self.config_update_count = 0
        self.chest_intrinsics: Optional[Dict[str, float]] = None
        transient_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        navigation_goal_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.phase_pub = self.create_publisher(
            String, "/current_task_phase", transient_qos)
        self.state_pub = self.create_publisher(
            String, "/v3/task_state", transient_qos)
        self.status_pub = self.create_publisher(
            Int32, "/current_task_status", transient_qos)
        self.task_object_count_pub = self.create_publisher(
            Int32, BOX_MOVE_TASK_OBJECT_COUNT_TOPIC, transient_qos)
        self.nav_target_pub = self.create_publisher(
            Point, "/current_nav_target", transient_qos)
        self.nav_yaw_pub = self.create_publisher(
            Float32, "/current_nav_yaw", transient_qos)
        self.navigation_goal_pub = self.create_publisher(
            String, AUTONOMOUS_NAVIGATION_GOAL_TOPIC, navigation_goal_qos)
        self.grip_pub = self.create_publisher(
            Int32, "/grip_command", 10)
        self.current_grip_state_pub = self.create_publisher(
            Int32, AUTONOMOUS_CURRENT_GRIP_TOPIC, transient_qos)
        self.tracker_command_pub = self.create_publisher(
            String, "/tracker_to_planner_cmd", 10)
        self.autonomous_heartbeat_pub = self.create_publisher(
            Bool, AUTONOMOUS_TASK_HEARTBEAT_TOPIC, 10)
        self.box_place_auto_command_pub = self.create_publisher(
            Point, BOX_PLACE_AUTO_COMMAND_TOPIC, 10)
        self.box_place_auto_center_pub = self.create_publisher(
            PointStamped, BOX_PLACE_AUTO_CENTER_TOPIC, transient_qos)
        self.box_place_auto_target_base_pub = self.create_publisher(
            PointStamped, BOX_PLACE_AUTO_TARGET_BASE_TOPIC, transient_qos)

        self.create_subscription(
            Point, "/target_map_3d", self._target_map_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            String, "/manipulation_holding_info", self._holding_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            String, HOLDING_STATE_HISTORY_TOPIC,
            self._holding_history_cb, transient_qos,
            callback_group=self.cb_group)
        self.create_subscription(
            String, "/tracker_to_planner_cmd", self._tracker_command_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            Point, BOX_TARGET_MAP_TOPIC, self._box_target_map_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            PoseArray, "/unload_place_targets_map", self._unload_place_targets_cb,
            transient_qos, callback_group=self.cb_group)
        self.create_subscription(
            String, BOX_PICK_LOCKED_CENTER_TOPIC, self._box_pick_locked_center_cb,
            transient_qos, callback_group=self.cb_group)
        self.camera_info_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.camera_info_subscription = self.create_subscription(
            CameraInfo, self.camera["chest_camera_info_topic"],
            self._chest_camera_info_cb, self.camera_info_qos,
            callback_group=self.cb_group)
        self.camera_info_topic = self.camera["chest_camera_info_topic"]
        self.create_subscription(
            String, "/grasp_selection_context",
            self._grasp_selection_context_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            String, "/selected_manipulation_hand", self._selected_hand_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            Bool, "/pick_scan_complete", self._pick_scan_complete_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            Int32, CONFIG_UPDATE_COUNT_TOPIC,
            self._config_update_count_cb, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            String, AUTONOMOUS_NAVIGATION_CONFIG_TOPIC,
            self._autonomous_navigation_config_cb, transient_qos,
            callback_group=self.cb_group)
        self.create_subscription(
            Int32, TASKRUN_TOPIC, self._taskrun_cb, 10,
            callback_group=self.cb_group)
        self.state = TaskState.IDLE
        self.state_epoch = 0
        self.state_command_sent = False
        self.current_grip_command = 0
        self.command_holding_seq = 0
        self.pick_command_not_before_mono = 0.0
        self._wait_log_keys: Set[str] = set()

        self.holding_right: Optional[int] = None
        self.holding_left: Optional[int] = None
        self.right_holds = False
        self.left_holds = False
        # 每只手只用最近一次明确状态1/3/7确定是否持物。6/8无论重复
        # 多少轮都不能覆盖它，例如1→6→8→6→8始终为空手。
        self.right_last_definitive_state: Optional[int] = None
        self.left_last_definitive_state: Optional[int] = None
        self.holding_seq = 0
        # 保存每只手压缩后的最近10个协议时序节点，例如：
        # 1→6→8 或 3→6→8。
        # 连续相同状态只增加次数，不新增位置；6/8本身不覆盖持物语义，
        # 语义由历史中最后一个明确的1/3/7决定。
        self.right_state_history: Deque[Tuple[int, int]] = deque(
            maxlen=HAND_STATE_HISTORY_MAX_NODES)
        self.left_state_history: Deque[Tuple[int, int]] = deque(
            maxlen=HAND_STATE_HISTORY_MAX_NODES)
        self.last_released_hand: Optional[str] = None
        self.last_acquired_hand: Optional[str] = None
        self.hello_right_armed = False
        self.hello_left_armed = False

        self.target_map_position: Optional[Tuple[float, float, float]] = None
        self.target_map_mono: Optional[float] = None
        # Tracker输出的两条箱体交互点中心，坐标在BASE_LINK下。
        self.box_interaction_center_base: Optional[Tuple[float, float, float]] = None
        self.box_interaction_center_click_id: Optional[int] = None
        self.box_pick_locked_center = None
        self.box_pick_locked_click_id = None
        # 本轮拟合得到的箱体高度，来自INTERACTION_GEOMETRY中的box_depth_m。
        # 自主放箱直接使用缓存的箱体中心高度。
        self.box_interaction_height_m: Optional[float] = None
        self.box_interaction_height_click_id: Optional[int] = None
        self.box_place_retry_navigation_seq: Optional[int] = None
        # 头部节点当前检测到的箱体中心（MAP），仅作为没有BASE_LINK几何时的备用。
        self.box_target_map_position: Optional[Tuple[float, float, float]] = None
        self.box_target_map_mono: Optional[float] = None

        # 导航命令ID在本进程内严格递增；第一次去A为1，任何重定位或重发
        # 都产生新ID，导航端可据此丢弃旧目标和旧结果。
        self.nav_command_id = 0
        self.active_nav_command_id: Optional[int] = None
        self.active_nav_command_payload: Optional[str] = None
        self.nav_command_accepted = False
        self.active_nav_status = 0
        self.last_navigation_memory_pair: Optional[Tuple[int, int]] = None
        self.nav_goal_pending = False
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status: Optional[int] = None
        # taskrun使用最后一次有效值锁存；保持旧流程兼容，启动默认允许导航。
        self.taskrun_enabled = True
        self.taskrun_last_value = 1
        # 导航端status=5后，当前目标不可自动重发；只能等状态切换或
        # taskrun从0上升到1时显式重新生成ID。
        self.navigation_cancelled_by_status = False
        # 导航成功后先发布task_status=0，释放导航模式；
        # 状态机仍留在导航状态等待机器人真正站立，再进入后续机械臂状态。
        self.nav_success_status_released = False
        self.current_goal_xy: Optional[Tuple[float, float]] = None
        self.pending_nav_target: Optional[Dict[str, float]] = None
        self.last_successful_nav_target: Optional[Dict[str, float]] = None
        self.action_position_checked_state: Optional[TaskState] = None
        self.unload_place_targets_map: Dict[str, Tuple[float, float, float]] = {}
        self.dynamic_place_repositioned: Set[Tuple[int, str]] = set()
        self.dynamic_place_unreachable_events = 0
        self.dynamic_place_waiting_failure_reset = False
        self.nav_a_resume_state: Optional[TaskState] = None
        self.box_pick_retry_waiting_for_clear = False
        self.box_pick_retry_count = 0
        self.box_pick_unreachable_events = 0
        self.a_pick_unreachable_events = 0
        self.box_reposition_in_progress = False
        self.box_reposition_count = 0
        self.box_reposition_resume_state: Optional[TaskState] = None
        self.box_pick_verify_resume_state: Optional[TaskState] = None
        self.box_pick_verify_started_mono = 0.0
        self.box_pick_verify_failed = False
        self.box_pick_verify_failure_published = False
        self.unload_pick_unreachable_events = 0
        self.object_place_unreachable_events = 0
        self.object_place_waiting_failure_reset = False
        # Tracker生成的click_id在进程内单调递增；跨A/B轮次保留最大值，
        # 防止旧的INTERACTION_GEOMETRY消息在新一轮被误当成当前箱体中心。
        self.last_box_click_id: Optional[int] = None
        # 进入BOX_PLACE时要求双手持箱；后续收到新的双手空闲反馈时，
        # 即使grip=11因为坐标变换问题没有成功发出，也允许手动放箱完成。
        self.box_place_holding_context = False
        self.box_place_target_published = False
        self.box_place_unreachable_count = 0
        self.box_place_waiting_failure_reset = False
        self.box_place_retry_publish_pending = False
        self.box_place_retry_due_mono: Optional[float] = None
        self.box_place_sticky_republish = False
        self.box_place_last_command: Optional[PointStamped] = None
        self.box_place_last_publish_mono = 0.0
        self.box_place_ready_since_mono: Optional[float] = None
        self.box_place_origin_nav_target: Optional[Dict[str, float]] = None
        self.box_place_auto_forward_current_m = float(
            self.nav_cfg["box_place_auto_forward_m"])

        self.required_pick_hand: Optional[str] = None
        self.first_pick_hand: Optional[str] = None
        # 本轮A点实际抓到并送入箱子的件数：0=尚未抓到，1=单件，2=双件。
        self.cycle_object_count = 0
        # 本轮从箱内取出并已放到箱外的物体数量。只有达到原本箱内数量后，
        # 才允许进入BOX_PICK_EMPTY搬空箱子。
        self.unload_placed_count = 0
        self.unload_return_to_second_after_place = False
        self.planner_selected_hand: Optional[str] = None
        # Tracker/交互节点之间已有唯一抓取 click_id。调度节点记录它，
        # 用于丢弃上一件物体迟到的选手消息。
        self.latest_grasp_click_id: Optional[int] = None
        self.last_grasp_context_click_id: Optional[int] = None
        self.unload_grasp_baseline_click_id: Optional[int] = None
        self.unload_grasp_active_click_id: Optional[int] = None
        self.pick_unreachable_waiting_failure_reset = False
        self._diagnostic_log_keys: Set[str] = set()
        self.target_based = False
        # A点目标物动态导航使用固定横向偏移；抓取状态6只重新选择物体，
        # 不再修改偏移或再次导航。
        self.active_pick_nav_offset_m = float(
            self.nav_cfg["target_nav_offset_m"])
        self.cycle_id = 0

        self._last_request_id = 0

        self._entry_handlers: Dict[TaskState, Callable[[], None]] = {
            TaskState.IDLE: self._enter_idle,
            TaskState.NAV_TO_A: self._enter_nav_to_a,
            TaskState.PICK_OBJECT_1: self._enter_pick,
            TaskState.PICK_OBJECT_2: self._enter_pick,
            TaskState.NAV_TO_B: lambda: self._enter_navigation("B_POINT"),
            TaskState.PLACE_OBJECT_1: self._enter_place,
            TaskState.PLACE_OBJECT_2: self._enter_place,
            TaskState.BOX_PICK_FULL: self._enter_box_pick,
            TaskState.NAV_TO_BOX_REPOSITION:
                self._enter_box_reposition_navigation,
            TaskState.BOX_PICK_VERIFY: self._enter_box_pick_verify,
            TaskState.NAV_TO_A_WITH_BOX:
                lambda: self._enter_navigation("A_POINT"),
            TaskState.BOX_PLACE_A: self._enter_box_place,
            TaskState.UNLOAD_OBJECT_1: self._enter_pick,
            TaskState.UNLOAD_OBJECT_2: self._enter_pick,
            TaskState.LEFT_HAND_PLACE: self._enter_dynamic_place,
            TaskState.RIGHT_HAND_PLACE: self._enter_dynamic_place,
            TaskState.BOX_PICK_EMPTY: self._enter_box_pick,
            TaskState.NAV_TO_B_WITH_BOX:
                lambda: self._enter_navigation("B_POINT"),
            TaskState.BOX_PLACE_B: self._enter_box_place,
            TaskState.NAV_TO_C: lambda: self._enter_navigation("C_POINT"),
            TaskState.HELLO: self._enter_hello,
            TaskState.RESET: self._enter_reset,
        }
        self._drive_handlers: Dict[TaskState, Callable[[], None]] = {
            TaskState.IDLE: self._drive_idle,
            TaskState.NAV_TO_A: self._drive_navigation,
            TaskState.PICK_OBJECT_1: self._drive_pick,
            TaskState.PICK_OBJECT_2: self._drive_pick,
            TaskState.NAV_TO_B: self._drive_navigation,
            TaskState.PLACE_OBJECT_1: self._drive_place,
            TaskState.PLACE_OBJECT_2: self._drive_place,
            TaskState.BOX_PICK_FULL: self._drive_box_pick,
            TaskState.NAV_TO_BOX_REPOSITION: self._drive_navigation,
            TaskState.BOX_PICK_VERIFY: self._drive_box_pick_verify,
            TaskState.NAV_TO_A_WITH_BOX: self._drive_navigation,
            TaskState.BOX_PLACE_A: self._drive_box_place,
            TaskState.UNLOAD_OBJECT_1: self._drive_pick,
            TaskState.UNLOAD_OBJECT_2: self._drive_pick,
            TaskState.LEFT_HAND_PLACE: self._drive_dynamic_place,
            TaskState.RIGHT_HAND_PLACE: self._drive_dynamic_place,
            TaskState.BOX_PICK_EMPTY: self._drive_box_pick,
            TaskState.NAV_TO_B_WITH_BOX: self._drive_navigation,
            TaskState.BOX_PLACE_B: self._drive_box_place,
            TaskState.NAV_TO_C: self._drive_navigation,
            TaskState.HELLO: self._drive_hello,
            TaskState.RESET: self._drive_reset,
        }

        self.watchdog_timer = self.create_timer(
            0.10, self._watchdog_tick, callback_group=self.cb_group)
        self.autonomous_heartbeat_timer = self.create_timer(
            AUTONOMOUS_TASK_HEARTBEAT_PERIOD_S,
            self._publish_autonomous_heartbeat,
            callback_group=self.cb_group)
        self.autonomous_task_state_timer = self.create_timer(
            AUTONOMOUS_TASK_STATE_REPUBLISH_PERIOD_S,
            self._republish_autonomous_task_state,
            callback_group=self.cb_group)
        self.navigation_goal_republish_timer = self.create_timer(
            AUTONOMOUS_NAVIGATION_GOAL_REPUBLISH_PERIOD_S,
            self._republish_navigation_goal,
            callback_group=self.cb_group)
        # 先声明自主模式，再发布首个任务阶段，保证头部节点不会把自主阶段
        # 消息误当成默认交互点追踪期间的输入。
        self._publish_autonomous_heartbeat()
        self._publish_task_object_count()
        camera = self.config["camera"]
        self.get_logger().info(
            f"基础配置已载入: {self.settings_path}；"
            f"自主流程配置已载入: {self.auto_settings_path}；"
            f"camera_topic_prefix={camera['topic_prefix']}，"
            f"camera_frame={camera['head_frame']}，"
            f"chest_frame={camera['chest_frame']}；"
            "清箱后使用箱体外扩OBB双短边中点动态放置；"
            f"A点计划{int(self.task_cfg['required_object_count'])}件，"
            "双件找不到第二件时允许自动回退到单件")
        self.cycle_id = 1
        self._transition(TaskState.NAV_TO_A, "节点启动，立即发布A点并开始第1轮")

    # ------------------------------------------------------------------
    # 基础状态、反馈和工具
    # ------------------------------------------------------------------

    def _publish_autonomous_heartbeat(self, active: bool = True) -> None:
        if not rclpy.ok():
            return
        self.autonomous_heartbeat_pub.publish(Bool(data=bool(active)))

    def _publish_task_object_count(self) -> None:
        """发布本轮任务配置中的箱内物体总数。"""
        if not rclpy.ok():
            return
        count = int(self.task_cfg["required_object_count"])
        self.task_object_count_pub.publish(Int32(data=count))
        self.get_logger().info(
            f"发布本轮任务物体总数: {BOX_MOVE_TASK_OBJECT_COUNT_TOPIC}="
            f"{count}（来自OBJECT_COUNT；判定节点据此解释箱内状态）")

    def _republish_autonomous_task_state(self) -> None:
        """周期性补发给头部节点的只读任务快照。

        阶段/细分状态/导航点使用瞬态本地QoS，理论上晚加入的订阅者可以
        收到最后一条；这里仍周期性补发，覆盖节点刚启动时的连接竞态和
        通信延迟。绝不在这里重发真实/grip_command动作。
        """
        if not rclpy.ok():
            return
        with self._lock:
            state = self.state
            definition = STATE_DEFINITIONS[state]
            task_status = (
                0
                if state in self.NAVIGATION_STATES
                and self.nav_success_status_released
                else definition.task_status
            )
            nav_target = (
                dict(self.pending_nav_target)
                if self.pending_nav_target is not None else None
            )
            grip = int(self.current_grip_command)
        self.phase_pub.publish(String(data=definition.phase))
        self.state_pub.publish(String(data=state.value))
        self.status_pub.publish(Int32(data=task_status))
        self.current_grip_state_pub.publish(Int32(data=grip))
        if nav_target is not None:
            self.nav_target_pub.publish(Point(
                x=float(nav_target["x"]), y=float(nav_target["y"]), z=0.0))
            self.nav_yaw_pub.publish(Float32(data=float(nav_target["yaw"])))

    def _republish_navigation_goal(self) -> None:
        """每秒补发当前有效导航命令；同一目标始终保持同一个ID。"""
        if not rclpy.ok():
            return
        with self._lock:
            if (
                not self.taskrun_enabled
                or self.navigation_cancelled_by_status
                or not self.nav_goal_pending
                or self.nav_command_accepted
                or self.active_nav_command_payload is None
            ):
                return
            payload = self.active_nav_command_payload
        self.navigation_goal_pub.publish(String(data=payload))

    def destroy_node(self) -> None:
        # 正常退出立即通知头部恢复默认模式；异常退出则由头部心跳超时兜底。
        try:
            if rclpy.ok():
                self._publish_autonomous_heartbeat(False)
        finally:
            try:
                super().destroy_node()
            finally:
                file_logger = getattr(self, "_file_logger", None)
                if file_logger is not None:
                    file_logger.close()

    @staticmethod
    def parse_holding_info(data: str) -> Tuple[int, int]:
        parts = [part.strip() for part in str(data).split("_")]
        if len(parts) != 2:
            raise ValueError("双手状态必须是“右手_左手”")
        parsed = []
        for part in parts:
            value = float(part)
            if not value.is_integer():
                raise ValueError(f"状态不是整数: {part!r}")
            state = int(value)
            if state not in (0, 1, 3, 6, 7, 8):
                raise ValueError(f"不支持的手状态: {state}")
            parsed.append(1 if state == 0 else state)
        return parsed[0], parsed[1]

    @staticmethod
    def _is_free_state(value: Optional[int]) -> bool:
        return value in (1, 7)

    @staticmethod
    def _update_definitive_hand_state(
        raw_state: int, previous_definitive_state: Optional[int]
    ) -> Optional[int]:
        """只允许1/3/7更新持物语义；6/8永远继承上一次明确状态。"""
        return (
            raw_state
            if raw_state in (1, 3, 7)
            else previous_definitive_state
        )

    @staticmethod
    def _last_definitive_from_history(
        history: Deque[Tuple[int, int]]
    ) -> Optional[int]:
        for state, _repeat_count in reversed(history):
            if state in (1, 3, 7):
                return state
        return None

    @staticmethod
    def _append_compressed_hand_state(
        history: Deque[Tuple[int, int]], state: int
    ) -> None:
        if history and history[-1][0] == state:
            previous_state, repeat_count = history[-1]
            history[-1] = (previous_state, repeat_count + 1)
        else:
            history.append((state, 1))

    @staticmethod
    def _parse_holding_history_snapshot(data: str) -> Dict[str, Any]:
        fields: Dict[str, str] = {}
        for item in str(data).split(";"):
            if "=" not in item:
                continue
            key, value = item.split("=", 1)
            fields[key.strip()] = value.strip()

        def parse_state(key: str) -> int:
            raw = fields.get(key, "")
            value = int(raw)
            if value not in (1, 3, 6, 7, 8):
                raise ValueError(f"{key}状态无效: {value}")
            return value

        def parse_definitive(key: str) -> Optional[int]:
            raw = fields.get(key, "")
            if raw.lower() in ("", "none", "unknown", "null", "-"):
                return None
            value = int(raw)
            if value not in (1, 3, 7):
                raise ValueError(f"{key}明确状态无效: {value}")
            return value

        def parse_history(key: str) -> Deque[Tuple[int, int]]:
            result: Deque[Tuple[int, int]] = deque(
                maxlen=HAND_STATE_HISTORY_MAX_NODES)
            raw = fields.get(key, "")
            if raw.lower() in ("", "none", "unknown", "null", "-"):
                return result
            for entry in raw.split(">"):
                state_text, count_text = entry.split("x", 1)
                state = int(state_text)
                count = int(count_text)
                if state not in (1, 3, 6, 7, 8) or count < 1:
                    raise ValueError(f"{key}时序节点无效: {entry}")
                result.append((state, count))
            return result

        right_history = parse_history("right_history")
        left_history = parse_history("left_history")
        right_definitive = parse_definitive("right_definitive")
        left_definitive = parse_definitive("left_definitive")
        return {
            "seq": int(fields.get("seq", "0")),
            "right": parse_state("right"),
            "left": parse_state("left"),
            "right_definitive": (
                right_definitive
                if right_definitive is not None
                else AutoNavigationV3._last_definitive_from_history(right_history)
            ),
            "left_definitive": (
                left_definitive
                if left_definitive is not None
                else AutoNavigationV3._last_definitive_from_history(left_history)
            ),
            "right_history": right_history,
            "left_history": left_history,
        }

    def _hand_history_text(self, hand: str) -> str:
        history = (
            self.right_state_history
            if hand == "right" else self.left_state_history
        )
        if not history:
            return "未知"
        return "→".join(str(state) for state, _repeat_count in history)

    def _holding_history_cb(self, message: String) -> None:
        """恢复头部节点持续保存的双手上下文，不伪造本次命令反馈。"""
        try:
            snapshot = self._parse_holding_history_snapshot(message.data)
        except (TypeError, ValueError) as exc:
            self._log_diagnostic_once(
                "holding-history-invalid",
                f"忽略无效双手时序快照: {message.data!r}: {exc}",
                level="warning",
            )
            return
        with self._lock:
            self.holding_right = int(snapshot["right"])
            self.holding_left = int(snapshot["left"])
            self.right_state_history.clear()
            self.right_state_history.extend(snapshot["right_history"])
            self.left_state_history.clear()
            self.left_state_history.extend(snapshot["left_history"])
            self.right_last_definitive_state = snapshot["right_definitive"]
            self.left_last_definitive_state = snapshot["left_definitive"]
            self.right_holds = self.right_last_definitive_state == 3
            self.left_holds = self.left_last_definitive_state == 3
            # 这是启动/同步快照，不是本次grip命令之后的反馈，不能增加
            # holding_seq，否则会误触发_post_command_holding_received()。
            if not self.state_command_sent:
                self.command_holding_seq = self.holding_seq

    def _both_exactly_held(self) -> bool:
        return self.holding_right == 3 and self.holding_left == 3

    def _both_free(self) -> bool:
        # 不能直接用当前原始状态判断。只认最近一次明确的1/3/7：
        # 1/7→6→8→6→8仍为空手，3→6→8→6→8仍为持物。
        return (
            self.right_last_definitive_state in (1, 7)
            and self.left_last_definitive_state in (1, 7)
        )

    def _unload_complete(self) -> bool:
        """只有本轮在B点装入的所有物体都已放到A点箱外才算清箱完成。"""
        return (
            self.cycle_object_count in (1, 2)
            and self.unload_placed_count == self.cycle_object_count
        )

    def _both_ready_for_box_pick(self) -> bool:
        """允许明确空手或空手上下文中的8；当前状态6不能发新抓箱指令。"""
        return (
            self._both_free()
            and self.holding_right in (1, 7, 8)
            and self.holding_left in (1, 7, 8)
        )

    def _new_box_holding_feedback(self) -> bool:
        """判断本轮是否收到新的双手持箱确认。

        不能只看当前值是否为3_3：进入BOX_PICK前可能已经残留一条旧的
        3_3反馈。command_holding_seq是进入本次箱体动作时的反馈基线，
        holding_seq超过它才表示这是本轮之后新收到的反馈。特别是连续
        不可达后，左右重定位会把state_command_sent清零，但人工抬箱后
        的新3_3仍然必须能够直接确认成功。
        """
        return (
            self.state_command_sent
            and self._both_exactly_held()
            and self.holding_seq > self.command_holding_seq
        )

    def _held_hands(self) -> Tuple[str, ...]:
        result = []
        if self.left_holds:
            result.append("left")
        if self.right_holds:
            result.append("right")
        return tuple(result)

    def _robot_standing(self) -> bool:
        return self._locomotion_mode() == 0

    def _locomotion_mode(self) -> Optional[int]:
        if MM is None:
            return None
        try:
            data = MM.LOCOMOTION_REFERENCE.get()
            raw = data.get("locomotion_mode", -1)
            return (
                int(np.ravel(raw)[0])
                if hasattr(raw, "__iter__")
                else int(raw)
            )
        except Exception:
            return None

    def _update_navigation_status_from_memory(self) -> None:
        """读取[request_id,status]，只处理当前导航命令ID的回执。"""
        if (
            self.state not in self.NAVIGATION_STATES
            or self.active_nav_command_id is None
        ):
            return
        if MMN is None:
            self._log_diagnostic_once(
                "navigation-memory-module-missing",
                "无法导入Play.Navigation.memory_manager，"
                "暂时不能读取navigation_status",
                level="error",
            )
            return

        try:
            data = MMN.NAVIGATION_COMMAND.get()
            raw = np.ravel(data["navigation_status"])
            if raw.size < 2:
                raise ValueError(
                    f"navigation_status长度必须至少为2，实际为{raw.size}")
            request_id = int(raw[0])
            status = int(raw[1])
        except Exception as exc:
            self._log_diagnostic_once(
                "navigation-memory-read-failed",
                f"读取共享内存navigation_status失败: {exc}",
                level="error",
            )
            return

        pair = (request_id, status)
        if pair == self.last_navigation_memory_pair:
            return
        self.last_navigation_memory_pair = pair
        active_id = int(self.active_nav_command_id)
        if request_id != active_id:
            self._log_diagnostic_once(
                f"navigation-memory-old-id:{active_id}:{request_id}:{status}",
                "忽略非当前导航回执: "
                f"active_id={active_id}, received_id={request_id}, "
                f"status={status}",
            )
            return
        if status not in range(7):
            self._log_diagnostic_once(
                f"navigation-memory-invalid-status:{active_id}:{status}",
                f"忽略导航ID={active_id}的非法status={status}",
                level="warning",
            )
            return

        self.active_nav_status = status
        self.nav_result_status = status
        if status == 0:
            self._log_diagnostic_once(
                f"navigation-waiting:{active_id}",
                f"导航命令ID={active_id}仍等待接收，继续每1秒发布",
            )
            return

        # 轮询可能直接看到2~6而错过短暂的1；这些状态都证明该ID已被
        # 导航端接收，因此都必须停止1Hz补发，避免重复提交相同任务。
        self.nav_command_accepted = True
        if status == 1:
            self._log_diagnostic_once(
                f"navigation-accepted:{active_id}",
                f"导航命令ID={active_id}已被接受，停止每1秒补发",
            )
        elif status == 2:
            self._log_diagnostic_once(
                f"navigation-executing:{active_id}",
                f"导航命令ID={active_id}正在执行，保持等待成功结果",
            )
        elif status == 3:
            self._log_diagnostic_once(
                f"navigation-canceling:{active_id}",
                f"导航命令ID={active_id}正在取消，等待最终状态",
                level="warning",
            )
        elif status == 4:
            # 只保存当前成功ID实际发送的目标，不能用可能已更新的待发目标。
            if self.active_nav_command_payload is not None:
                succeeded_command = json.loads(self.active_nav_command_payload)
                self.last_successful_nav_target = {
                    key: float(succeeded_command[key]) for key in ("x", "y", "yaw")}
            self.nav_goal_pending = False
            self.nav_succeeded = True
            self.nav_failed = False
            self._log_diagnostic_once(
                f"navigation-succeeded:{active_id}",
                f"共享内存确认当前导航成功: id={active_id}, status=4",
            )
        elif status == 5:
            self.nav_goal_pending = False
            self.nav_succeeded = False
            self.nav_failed = False
            self.navigation_cancelled_by_status = True
            self._log_diagnostic_once(
                f"navigation-canceled-no-retry:{active_id}",
                f"当前导航命令已取消: id={active_id}, status=5；"
                "不再重发同一个导航点，等待taskrun从0切换为1或进入新的导航状态",
                level="warning",
            )
        else:
            self.nav_goal_pending = False
            self.nav_succeeded = False
            self.nav_failed = True
            result_text = "已中止或提交失败"
            self._log_diagnostic_once(
                f"navigation-failed:{active_id}:{status}",
                f"当前导航{result_text}: id={active_id}, status={status}；"
                "将使用新ID重新发送",
                level="warning",
            )

    def _log_wait(self, detail: str, every_s: float = 2.0) -> None:
        """每个状态阶段的同一语义等待原因只打印一次。

        数值会随反馈变化（例如投影像素、反馈序号、目标年龄），不能让
        这些动态数字把同一个等待事件伪装成新日志。every_s保留兼容旧
        调用方，但等待诊断不再按时间重复刷屏。
        """
        normalized = re.sub(
            r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?",
            "#",
            detail,
        )
        key = f"{self.state.value}:{self.state_epoch}:{normalized}"
        if key in self._wait_log_keys:
            return
        self._wait_log_keys.add(key)
        self.get_logger().info(
            f"等待诊断 state={self.state.value}: {detail}; "
            f"right={self.holding_right}, left={self.holding_left}, "
            f"holds={self._held_hands()}, command_sent={self.state_command_sent}, "
            f"feedback_seq={self.holding_seq}, "
            f"command_baseline_seq={self.command_holding_seq}, "
            f"post_command_feedback={self._post_command_holding_received()}, "
            f"right_history={self._hand_history_text('right')}, "
            f"left_history={self._hand_history_text('left')}, "
            f"right_context={self.right_last_definitive_state}, "
            f"left_context={self.left_last_definitive_state}")

    def _log_diagnostic_once(
        self, key: str, detail: str, level: str = "info"
    ) -> None:
        """同一诊断事件只打印一次，避免重复日志掩盖真正的时序。"""
        if key in self._diagnostic_log_keys:
            return
        self._diagnostic_log_keys.add(key)
        logger = self.get_logger()
        if level == "warning":
            logger.warning(detail)
        elif level == "error":
            logger.error(detail)
        else:
            logger.info(detail)

    def _post_command_holding_received(self) -> bool:
        return (
            self.state_command_sent
            and self.holding_seq > self.command_holding_seq
        )

    def _publish_grip(self, command: int) -> None:
        self.current_grip_command = int(command)
        self.grip_pub.publish(Int32(data=int(command)))
        # 这是给头部节点恢复当前任务上下文的只读快照，不是机械臂动作重发。
        self.current_grip_state_pub.publish(
            Int32(data=self.current_grip_command))
        self.get_logger().info(
            f"发送 /grip_command={command}，"
            f"state={self.state.value}, epoch={self.state_epoch}")

    def _republish_box_pick_command(self, right: int, left: int) -> None:
        """搬箱不可达时通过grip上升沿让头部重新发布箱体像素。

        auto节点不伪造像素点；先发0清除旧的grip=10上升沿，再发10让头部
        重新低头检测并把最新箱体像素发布到/interaction_coordinates；同一轮
        状态6由调用方锁住，避免重复发送。
        """
        self.box_pick_retry_count += 1
        attempt = self.box_pick_retry_count
        self._publish_grip(0)
        self._mark_command_sent()
        self._publish_grip(10)
        self._log_diagnostic_once(
            f"box-pick-republish:{self.state_epoch}:{self.holding_seq}",
            f"{self.state.value}第{attempt}次收到新鲜不可达"
            f"(right={right},left={left})：已发送grip=0→10，"
            "触发头部重新低头检测并发布箱体像素和搬箱命令；同一轮状态6不重复触发",
            level="warning",
        )

    def _mark_command_sent(self) -> None:
        self.state_command_sent = True
        self.command_holding_seq = self.holding_seq

    def _transition(self, new_state: TaskState, reason: str) -> None:
        # 状态赋值、状态快照发布和进入动作必须是一个原子过程；RLock允许
        # 已持锁的ROS回调继续调用本函数，同时阻止其它线程看到“已换状态但
        # 尚未执行进入动作”的中间状态。
        with self._lock:
            self._transition_locked(new_state, reason)

    def _transition_locked(self, new_state: TaskState, reason: str) -> None:
        previous = getattr(self, "state", None)
        if previous in self.NAVIGATION_STATES and new_state != previous:
            self._cancel_navigation()
        if new_state in self.NAVIGATION_STATES and new_state != previous:
            # 先清掉上一段导航结果，再公开新导航状态。否则watchdog可能把
            # B点成功残留误认为C点导航已经成功。
            self.nav_succeeded = False
            self.nav_failed = False
            self.nav_result_status = None
        self.state = new_state
        self.state_epoch += 1
        # 每个新动作独立检查；补导航返回同一动作时保留结果，防止循环补导航。
        if (new_state not in self.NAVIGATION_STATES
                and previous != TaskState.NAV_TO_BOX_REPOSITION):
            self.action_position_checked_state = None
        # state_epoch已经参与等待日志key；保留历史手状态，但每个新状态
        # 允许重新报告一次新的等待原因。
        self.state_command_sent = False
        self.command_holding_seq = self.holding_seq
        self.last_released_hand = None
        self.last_acquired_hand = None
        self.hello_right_armed = False
        self.hello_left_armed = False
        self.pick_unreachable_waiting_failure_reset = False
        self.pick_command_not_before_mono = 0.0
        if previous in self.NAVIGATION_STATES and new_state in self.PICK_STATES:
            self.pick_command_not_before_mono = (
                time.monotonic() + PICK_SETTLE_AFTER_STANDING_S)

        definition = STATE_DEFINITIONS[new_state]
        self.state_pub.publish(String(data=new_state.value))
        self.phase_pub.publish(String(data=definition.phase))
        self.status_pub.publish(Int32(data=definition.task_status))
        old_text = previous.value if isinstance(previous, TaskState) else "NONE"
        self.get_logger().info(
            f"状态 {old_text} -> {new_state.value}: {reason}")
        self._entry_handlers[new_state]()

    def _watchdog_tick(self) -> None:
        if not rclpy.ok():
            return
        with self._lock:
            try:
                self._update_navigation_status_from_memory()
                self._drive_handlers[self.state]()
            except Exception as exc:
                self.get_logger().error(
                    f"状态驱动异常 state={self.state.value}: {exc}")

    def _autonomous_navigation_config_cb(self, message: String) -> None:
        """接收command_manager发布的导航配置快照并更新运行时参数。"""
        with self._lock:
            try:
                payload = json.loads(message.data)
                if not isinstance(payload, dict):
                    raise ValueError("配置消息必须是JSON对象")

                def vector(key: str, size: int) -> Tuple[float, ...]:
                    raw = payload.get(key)
                    if not isinstance(raw, list) or len(raw) != size:
                        raise ValueError(f"{key}必须是长度为{size}的数组")
                    values = tuple(float(value) for value in raw)
                    if not all(math.isfinite(value) for value in values):
                        raise ValueError(f"{key}包含非有限数值")
                    return values

                def integer(key: str) -> int:
                    value = payload.get(key)
                    if isinstance(value, bool):
                        raise ValueError(f"{key}不能是布尔值")
                    result = int(value)
                    if float(value) != result:
                        raise ValueError(f"{key}必须是整数")
                    return result

                object_count = integer("OBJECT_COUNT")
                if object_count not in (1, 2):
                    raise ValueError("OBJECT_COUNT必须是1或2")
                a_offset = vector("A_POINT_OFFSET", 2)
                b_offset = vector("B_POINT_OFFSET", 2)
                a_point = vector("A_POINT", 3)
                b_point = vector("B_POINT", 3)
                c_point = vector("C_POINT", 3)
                waypoint_ids = {
                    "A_POINT": integer("A_POINT_ID"),
                    "B_POINT": integer("B_POINT_ID"),
                    "C_POINT": integer("C_POINT_ID"),
                }

                config = dict(self.config)
                navigation = dict(self.nav_cfg)
                waypoints = {
                    name: dict(value)
                    for name, value in self.waypoints.items()
                }
                offsets = {
                    name: dict(value)
                    for name, value in self.nav_cfg["offsets"].items()
                }
                waypoints["A_POINT"] = dict(
                    zip(("x", "y", "yaw"), a_point))
                waypoints["B_POINT"] = dict(
                    zip(("x", "y", "yaw"), b_point))
                waypoints["C_POINT"] = dict(
                    zip(("x", "y", "yaw"), c_point))
                offsets["A_POINT"] = {
                    "forward": a_offset[0], "left": a_offset[1]}
                offsets["B_POINT"] = {
                    "forward": b_offset[0], "left": b_offset[1]}
                navigation["waypoints"] = waypoints
                navigation["waypoint_ids"] = waypoint_ids
                navigation["offsets"] = offsets
                task = dict(self.task_cfg)
                task["required_object_count"] = object_count
                task["allow_partial_load"] = object_count == 2
                config["navigation"] = navigation
                config["task"] = task
                validate_config(config)
            except (TypeError, ValueError, json.JSONDecodeError) as exc:
                self.get_logger().error(
                    f"忽略无效自主导航配置话题消息: {exc}")
                return

            previous_count = int(self.task_cfg["required_object_count"])
            self.config = config
            self.nav_cfg = navigation
            self.task_cfg = task
            self.waypoints = waypoints
            self.waypoint_ids = waypoint_ids
            if previous_count != object_count:
                self._publish_task_object_count()
            self.get_logger().info(
                "已从/autonomous_navigation_config更新导航参数: "
                f"OBJECT_COUNT={object_count}, "
                f"A_ID={waypoint_ids['A_POINT']}, "
                f"B_ID={waypoint_ids['B_POINT']}, "
                f"C_ID={waypoint_ids['C_POINT']}")

    def _config_update_count_cb(self, message: Int32) -> None:
        """兼容旧配置计数话题；导航配置只从专用ROS话题更新。"""
        del message

    def _taskrun_cb(self, message: Int32) -> None:
        """锁存/taskrun：0暂停当前导航，1在上升沿恢复并重发一次。"""
        try:
            value = int(message.data)
        except (TypeError, ValueError):
            return
        if value not in (0, 1):
            self._log_diagnostic_once(
                f"taskrun-invalid:{value}",
                f"忽略无效{TASKRUN_TOPIC}={value}，只接受0或1",
                level="warning",
            )
            return
        with self._lock:
            previous = self.taskrun_enabled
            self.taskrun_last_value = value
            self.taskrun_enabled = value == 1
            if previous == self.taskrun_enabled:
                return
            if not self.taskrun_enabled:
                # 只停止本节点继续发送/补发；导航端的实际停止由其status=5回执确认。
                self.nav_goal_pending = False
                self._log_diagnostic_once(
                    f"taskrun-paused:{self.state_epoch}:{self.active_nav_command_id}",
                    f"收到{TASKRUN_TOPIC}=0：暂停当前导航目标发送，保持taskrun=0直到收到1",
                    level="warning",
                )
                return

            self.navigation_cancelled_by_status = False
            self.nav_goal_pending = False
            self.nav_succeeded = False
            self.nav_failed = False
            self.nav_result_status = None
            if (
                self.state in self.NAVIGATION_STATES
                and self.pending_nav_target is not None
            ):
                self._log_diagnostic_once(
                    f"taskrun-resume:{self.state_epoch}:{self.nav_command_id + 1}",
                    f"收到{TASKRUN_TOPIC}=1：恢复当前导航目标并至少发布一次新ID",
                )
                self._dispatch_navigation_goal(self.pending_nav_target)

    def _next_request_id(self) -> int:
        candidate = max(
            int(self.get_clock().now().nanoseconds),
            self._last_request_id + 4096,
        )
        self._last_request_id = candidate
        return candidate

    # ------------------------------------------------------------------
    # ROS反馈回调
    # ------------------------------------------------------------------

    def _holding_cb(self, message: String) -> None:
        with self._lock:
            try:
                right, left = self.parse_holding_info(message.data)
            except Exception as exc:
                self.get_logger().warning(
                    f"忽略无效 /manipulation_holding_info="
                    f"{message.data!r}: {exc}")
                return

            old_right_holds = self.right_holds
            old_left_holds = self.left_holds
            previous_raw = (self.holding_right, self.holding_left)

            self.holding_seq += 1
            self._append_compressed_hand_state(self.right_state_history, right)
            self._append_compressed_hand_state(self.left_state_history, left)
            # last_definitive_state是独立于10段显示历史的持久上下文。
            # 只有明确的1/3/7可以改变它；6/8即使重复很多轮也不能
            # 把此前的1或3冲掉。
            if right in (1, 3, 7):
                self.right_last_definitive_state = right
            if left in (1, 3, 7):
                self.left_last_definitive_state = left
            self.right_holds = self.right_last_definitive_state == 3
            self.left_holds = self.left_last_definitive_state == 3
            # 6/8不修改last_definitive_state和holds。节点启动后若只收到
            # 6/8而没有任何1/3/7历史，则上下文保持未知，不擅自执行动作。

            self.holding_right = right
            self.holding_left = left
            self.last_released_hand = None
            self.last_acquired_hand = None
            if old_right_holds and not self.right_holds:
                self.last_released_hand = "right"
            elif old_left_holds and not self.left_holds:
                self.last_released_hand = "left"
            if not old_right_holds and self.right_holds:
                self.last_acquired_hand = "right"
            elif not old_left_holds and self.left_holds:
                self.last_acquired_hand = "left"

            if previous_raw != (right, left):
                self.get_logger().info(
                    f"双手反馈: right={right}(明确态="
                    f"{self.right_last_definitive_state},持物={self.right_holds}), "
                    f"left={left}(明确态={self.left_last_definitive_state},"
                    f"持物={self.left_holds}), seq={self.holding_seq}, "
                    f"right_history={self._hand_history_text('right')}, "
                    f"left_history={self._hand_history_text('left')}")
                if self.state in self.BOX_PICK_STATES and self.state_command_sent:
                    self.get_logger().info(
                        "搬箱反馈判定: 仅 right=3 且 left=3 才表示双手已持箱并进入导航；"
                        f"当前为 right={right}, left={left}，继续等待。")

            if self.state in self.PICK_STATES:
                any_unreachable = right == 6 or left == 6
                if (
                    self.pick_unreachable_waiting_failure_reset
                    and not any_unreachable
                ):
                    self.pick_unreachable_waiting_failure_reset = False
                right_entered_unreachable = (
                    right == 6 and previous_raw[0] != 6)
                left_entered_unreachable = (
                    left == 6 and previous_raw[1] != 6)
                relevant = (
                    right_entered_unreachable or left_entered_unreachable)
                if (
                    relevant
                    and self.state_command_sent
                    and not self.pick_unreachable_waiting_failure_reset
                ):
                    self.pick_unreachable_waiting_failure_reset = True
                    failed_hand = (
                        "right" if right_entered_unreachable
                        else "left"
                    )
                    if self.state in (
                        TaskState.UNLOAD_OBJECT_1,
                        TaskState.UNLOAD_OBJECT_2,
                    ):
                        self.unload_pick_unreachable_events += 1
                        threshold = int(
                            self.nav_cfg["unload_pick_reposition_failures"])
                        if self.unload_pick_unreachable_events >= threshold:
                            if not self._start_box_lateral_reposition(
                                self.unload_pick_unreachable_events):
                                self._handle_pick_unreachable(failed_hand)
                            return
                    elif self.state in (
                        TaskState.PICK_OBJECT_1,
                        TaskState.PICK_OBJECT_2,
                    ):
                        self.a_pick_unreachable_events += 1
                        if self.a_pick_unreachable_events >= A_PICK_REPOSITION_AFTER_UNREACHABLES:
                            if self._start_a_pick_reposition(
                                self.a_pick_unreachable_events):
                                return
                            # 没有目标物坐标或已经到达最小10cm档位时，
                            # 保留当前导航位置，仅重新选择一次抓取目标。
                            self.a_pick_unreachable_events = 0
                    self._handle_pick_unreachable(failed_hand)
                    return

        if self.state in self.DYNAMIC_PLACE_STATES and self.state_command_sent:
            hand = "left" if self.state == TaskState.LEFT_HAND_PLACE else "right"
            raw = left if hand == "left" else right
            previous = previous_raw[1] if hand == "left" else previous_raw[0]
            if raw != 6:
                self.dynamic_place_waiting_failure_reset = False
            if (raw == 6 and previous != 6
                    and not self.dynamic_place_waiting_failure_reset):
                self.dynamic_place_waiting_failure_reset = True
                self.dynamic_place_unreachable_events += 1
                if self.dynamic_place_unreachable_events >= 3:
                    self._start_dynamic_place_reposition(hand)
                return

        if (
            self.state in self.PLACE_STATES
            and self.state_command_sent
        ):
            any_unreachable = right == 6 or left == 6
            if (
                self.object_place_waiting_failure_reset
                and not any_unreachable
            ):
                self.object_place_waiting_failure_reset = False
            entered_unreachable = (
                (right == 6 and previous_raw[0] != 6)
                or (left == 6 and previous_raw[1] != 6)
            )
            if entered_unreachable and not self.object_place_waiting_failure_reset:
                self.object_place_waiting_failure_reset = True
                self.object_place_unreachable_events += 1
                threshold = int(
                    self.nav_cfg["object_place_reposition_failures"])
                if self.object_place_unreachable_events >= threshold:
                    self._start_box_lateral_reposition(
                        self.object_place_unreachable_events)
                    return
                self._log_diagnostic_once(
                    f"object-place-unreachable:{self.state_epoch}:"
                    f"{self.object_place_unreachable_events}",
                    f"{self.state.value}放置收到第{self.object_place_unreachable_events}次新鲜不可达，"
                    "保留当前流程并等待头部切换下一个放置候选",
                    level="warning",
                )
                return

        if (
            self.state in self.BOX_PICK_STATES
            and self.state_command_sent
            and not self.box_reposition_in_progress
        ):
            any_unreachable = right == 6 or left == 6
            if self.box_pick_retry_waiting_for_clear and not any_unreachable:
                self.box_pick_retry_waiting_for_clear = False
                self._log_diagnostic_once(
                    f"box-pick-retry-unlocked:{self.state_epoch}:{self.holding_seq}",
                    "搬箱双手已退出状态6，下一次新鲜状态6允许重新发布一次箱体像素和命令",
                )
            entered_unreachable = (
                (right == 6 and previous_raw[0] != 6)
                or (left == 6 and previous_raw[1] != 6)
            )
            if entered_unreachable and not self.box_pick_retry_waiting_for_clear:
                self.box_pick_retry_waiting_for_clear = True
                self.box_pick_unreachable_events += 1
                box_pick_threshold = int(
                    self.nav_cfg["box_pick_reposition_failures"])
                if self.box_pick_unreachable_events >= box_pick_threshold:
                    if not self._start_box_lateral_reposition():
                        self._republish_box_pick_command(right, left)
                else:
                    self._republish_box_pick_command(right, left)
                return

        if (
            self.state in self.BOX_PLACE_STATES
            and self.state_command_sent
            and not self.box_place_sticky_republish
        ):
            any_unreachable = right == 6 or left == 6
            if self.box_place_waiting_failure_reset and not any_unreachable:
                self.box_place_waiting_failure_reset = False
                self.get_logger().info(
                    "自主放箱双手均已退出状态6，下一次状态6将计为新的不可达尝试")
            entered_unreachable = (
                (right == 6 and previous_raw[0] != 6)
                or (left == 6 and previous_raw[1] != 6)
            )
            if entered_unreachable and not self.box_place_waiting_failure_reset:
                self.box_place_waiting_failure_reset = True
                self._handle_box_place_unreachable(right, left)
                return

        self._drive_handlers[self.state]()

    @staticmethod
    def _finite_point3(value: Any) -> Optional[Tuple[float, float, float]]:
        if not isinstance(value, (list, tuple)) or len(value) < 3:
            return None
        try:
            point = tuple(float(value[index]) for index in range(3))
        except (TypeError, ValueError):
            return None
        return point if all(math.isfinite(item) for item in point) else None

    def _box_pick_locked_center_cb(self, message: String) -> None:
        """仅使用交互节点首次发布搬箱轨迹后确认的中心；同一点击不覆盖。"""
        try:
            payload = json.loads(message.data)
            if payload.get("frame_id") != BASE_FRAME:
                return
            click_id = int(payload["click_id"])
            center = self._finite_point3(payload.get("box_center_base"))
            if click_id <= 0 or center is None:
                return
        except (ValueError, TypeError, KeyError, AttributeError):
            return
        with self._lock:
            if (self.box_pick_locked_click_id is not None
                    and click_id <= self.box_pick_locked_click_id):
                return
            self.box_pick_locked_click_id = click_id
            self.box_pick_locked_center = center

    def _tracker_command_cb(self, message: String) -> None:
        """记录抓取代际，并缓存Tracker发布的箱体交互中心。"""
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                return
            mode = str(payload.get("mode", "")).upper()
            if mode == "INTERACTION_GEOMETRY":
                task = str(payload.get("task", "")).strip().lower()
                if task != "box" or bool(payload.get("pose_correction", False)):
                    return
                click_id = int(payload["click_id"])
                if click_id <= 0:
                    return
                frame_id = str(payload.get("frame_id", BASE_FRAME)).strip()
                if frame_id and frame_id != BASE_FRAME:
                    return
                box_height: Optional[float] = None
                try:
                    candidate_height = float(payload.get("box_depth_m"))
                    if math.isfinite(candidate_height) and candidate_height > 1e-4:
                        box_height = candidate_height
                except (TypeError, ValueError):
                    pass
                with self._lock:
                    if self.state not in self.BOX_PICK_STATES:
                        return
                    if (
                        self.last_box_click_id is not None
                        and click_id < self.last_box_click_id
                    ):
                        return
                    new_click = (
                        self.last_box_click_id is None
                        or click_id > self.last_box_click_id
                    )
                    self.last_box_click_id = max(
                        self.last_box_click_id or click_id, click_id)
                    if new_click:
                        self.box_interaction_center_base = None
                        self.box_interaction_center_click_id = None
                        self.box_interaction_height_m = None
                        self.box_interaction_height_click_id = None
                    if box_height is not None:
                        self.box_interaction_height_m = box_height
                        self.box_interaction_height_click_id = click_id
                    center = self._finite_point3(payload.get("box_center_base"))
                    if center is None:
                        left = self._finite_point3(payload.get("left_contact_base"))
                        right = self._finite_point3(payload.get("right_contact_base"))
                        if left is not None and right is not None:
                            center = tuple(
                                0.5 * (left[index] + right[index])
                                for index in range(3))
                    if center is not None:
                        self.box_interaction_center_base = center
                        self.box_interaction_center_click_id = click_id
                return
            if mode not in ("GRASP", "GRASP_AND_PLACE"):
                return
            click_id = int(payload["click_id"])
            if click_id <= 0:
                return
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return
        with self._lock:
            if (
                self.latest_grasp_click_id is None
                or click_id > self.latest_grasp_click_id
            ):
                previous = self.latest_grasp_click_id
                self.latest_grasp_click_id = click_id
                self._log_diagnostic_once(
                    f"tracker-grasp-click:{click_id}",
                    f"抓取命令代际更新: click_id={click_id}，"
                    f"previous={previous}，state={self.state.value}，"
                    f"cycle={self.cycle_id}，unload_count="
                    f"{self.unload_placed_count}/{self.cycle_object_count}")

    def _grasp_selection_context_cb(self, message: String) -> None:
        """检查最终选手；两件物体的第二件冲突时先释放当前持物。"""
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                return
            if str(payload.get("mode", "")).upper() != "GRASP_SELECTION":
                return
            click_id = int(payload["click_id"])
            hand = str(payload["hand"]).strip().lower()
            force_edge = bool(payload.get("force_edge", False))
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            self.get_logger().warning(
                f"忽略格式错误的抓取选手上下文: {message.data!r}")
            return
        if click_id <= 0 or hand not in ("left", "right"):
            return

        with self._lock:
            self.last_grasp_context_click_id = max(
                self.last_grasp_context_click_id or click_id, click_id)
            self.latest_grasp_click_id = max(
                self.latest_grasp_click_id or click_id, click_id)
            self.planner_selected_hand = hand

            if (
                self.state != TaskState.UNLOAD_OBJECT_2
                or self.cycle_object_count != 2
                or not self.state_command_sent
            ):
                self._log_diagnostic_once(
                    f"grasp-context-deferred:{click_id}:{self.state.value}:{self.state_epoch}",
                    f"收到贴边选手上下文但当前不执行同手冲突处理: click_id={click_id}，"
                    f"hand={hand}，force_edge={force_edge}，state={self.state.value}，"
                    f"command_sent={self.state_command_sent}，"
                    f"holding=right:{self.holding_right},left:{self.holding_left}")
                return

            baseline = self.unload_grasp_baseline_click_id
            if baseline is not None and click_id <= baseline:
                self._log_diagnostic_once(
                    f"grasp-context-old:{click_id}:{baseline}",
                    f"忽略旧贴边选手消息: click_id={click_id}，"
                    f"本次UNLOAD_OBJECT_2基准={baseline}，"
                    f"state={self.state.value}，holding=right:{self.holding_right},"
                    f"left:{self.holding_left}")
                return
            if (
                self.latest_grasp_click_id is not None
                and click_id < self.latest_grasp_click_id
            ):
                self._log_diagnostic_once(
                    f"grasp-context-late:{click_id}:{self.latest_grasp_click_id}",
                    f"忽略过期贴边选手消息: click_id={click_id}，"
                    f"当前Tracker最新click_id={self.latest_grasp_click_id}",
                    )
                return
            if self.unload_grasp_active_click_id == click_id:
                return

            # 同一个当前目标的上下文只消费一次。即使第一次到达时强制
            # 选择的手还是空闲，后续重复发布也不能在它抓取成功后再次
            # 被解释成“当前持物手冲突”。
            self.unload_grasp_active_click_id = click_id
            if len(self._held_hands()) != 1 or hand not in self._held_hands():
                self._log_diagnostic_once(
                    f"grasp-context-free-hand:{click_id}:{hand}",
                    f"已消费当前贴边选手上下文: click_id={click_id}，hand={hand}，"
                    f"但该手当前未与唯一持物手冲突；holding=right:{self.holding_right},"
                    f"left:{self.holding_left}，不切换放置状态")
                return
            # 交互节点已发布最终选手；如果第二件抓取选中的手仍持物，
            # 先把该手的物体放到箱外，再回箱重新抓第二件。
            self.unload_return_to_second_after_place = True
            next_state = (
                TaskState.LEFT_HAND_PLACE if hand == "left"
                else TaskState.RIGHT_HAND_PLACE
            )
            self.get_logger().warning(
                f"当前抓取click_id={click_id}的贴边选手为已持物的{hand}手："
                "先放置当前物体，放置完成后回到UNLOAD_OBJECT_2再抓第二件")
            self._transition(
                next_state, f"当前贴边目标强制使用{hand}手，先释放该手")

    def _selected_hand_cb(self, message: String) -> None:
        """保留旧纯手别话题，仅用于记录，不再据此触发调度状态转移。"""
        hand = message.data.strip().lower()
        if hand not in ("left", "right"):
            return
        with self._lock:
            self.planner_selected_hand = hand

    def _target_map_cb(self, message: Point) -> None:
        with self._lock:
            if self.state not in (
                self.PICK_STATES | {TaskState.NAV_TO_A}
            ):
                return
            incoming = (
                float(message.x), float(message.y), float(message.z))
            now_mono = time.monotonic()
            changed = True
            if self.target_map_position is not None:
                changed = (
                    math.hypot(
                        incoming[0] - self.target_map_position[0],
                        incoming[1] - self.target_map_position[1],
                    )
                    > float(self.nav_cfg["target_position_deadband_m"])
                )
            if changed or self.state in self.PICK_STATES:
                self.target_map_position = incoming
            self.target_map_mono = now_mono
            if changed:
                self.get_logger().info(
                    "收到/更新 /target_map_3d: "
                    f"({incoming[0]:.3f},{incoming[1]:.3f},{incoming[2]:.3f}); "
                    f"state={self.state.value}")

            if self.state == TaskState.NAV_TO_A and changed:
                adjusted = self._compute_dynamic_a_target(
                    hand=self.required_pick_hand)
                if adjusted is not None:
                    if self.current_goal_xy is None or math.hypot(
                        adjusted["x"] - self.current_goal_xy[0],
                        adjusted["y"] - self.current_goal_xy[1],
                    ) > float(self.nav_cfg["goal_retarget_deadband_m"]):
                        self.target_based = True
                        self.pending_nav_target = adjusted
                        self.get_logger().info(
                            "A点导航途中收到新目标，发布新ID并动态重定位")
                        self._dispatch_navigation_goal(adjusted)
            self._drive_handlers[self.state]()

    def _box_target_map_cb(self, message: Point) -> None:
        """缓存头部当前检测到的箱体MAP中心，供B点对齐时备用。"""
        incoming = (
            float(message.x), float(message.y), float(message.z))
        if not all(math.isfinite(value) for value in incoming):
            return
        with self._lock:
            self.box_target_map_position = incoming
            self.box_target_map_mono = time.monotonic()

    def _unload_place_targets_cb(self, message: PoseArray) -> None:
        # 沿用交互节点的协议：MAP坐标，依次为左手、右手实际放置点。
        with self._lock:
            if self.state != TaskState.BOX_PLACE_A:
                return
            self.unload_place_targets_map.clear()
            if message.header.frame_id != MAP_FRAME or len(message.poses) != 2:
                return
            points = [
                (float(p.position.x), float(p.position.y), float(p.position.z))
                for p in message.poses]
            if all(math.isfinite(v) for point in points for v in point):
                self.unload_place_targets_map = dict(zip(("left", "right"), points))

    def _check_action_position(self) -> bool:
        """动作前与最近成功ID的导航目标比较，每个动作最多补导航一次。"""
        if self.action_position_checked_state == self.state:
            return True
        if not self._robot_standing():
            self._log_wait("动作前等待机器人站立，再检查底盘位置")
            return False
        target = self.last_successful_nav_target
        if target is None:
            self._log_wait("动作前缺少上次成功导航目标，暂不执行动作")
            return False
        try:
            transform = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
            position = transform.transform.translation
            distance = math.hypot(position.x - target["x"], position.y - target["y"])
        except Exception:
            self._log_wait("动作前等待MAP到底盘的坐标变换")
            return False
        if not math.isfinite(distance):
            return False
        self.action_position_checked_state = self.state
        if distance <= 0.20:
            return True
        self._publish_grip(0)
        self.box_reposition_resume_state = self.state
        self.box_reposition_in_progress = True
        self.pending_nav_target = dict(target)
        self._transition(
            TaskState.NAV_TO_BOX_REPOSITION,
            f"{self.state.value}动作前底盘偏离上次成功导航点"
            f"{distance:.3f}m，超过20cm，补导航一次")
        return False

    def _start_dynamic_place_reposition(self, hand: str) -> bool:
        key = (self.unload_placed_count, hand)
        if key in self.dynamic_place_repositioned:
            self._log_diagnostic_once(
                f"dynamic-place-reposition-used:{self.cycle_id}:{key}",
                "当前物体放置已补导航一次，仍不可达时保留放置流程，不再导航",
                level="warning")
            return False
        point = self.unload_place_targets_map.get(hand)
        current = self.last_successful_nav_target
        if point is None or current is None:
            self._log_diagnostic_once(
                f"dynamic-place-reposition-missing:{self.state_epoch}",
                "放置已三次不可达，但缺少实际放置点或成功导航点，暂不重导航",
                level="warning")
            return False
        yaw = current["yaw"]
        left_axis = (-math.sin(yaw), math.cos(yaw))
        lateral = ((point[0] - current["x"]) * left_axis[0]
                   + (point[1] - current["y"]) * left_axis[1])
        # 右手：底盘在放置点左20cm；左手相反。前后和朝向保持不变。
        lateral += 0.20 if hand == "right" else -0.20
        target = dict(current)
        target["x"] += lateral * left_axis[0]
        target["y"] += lateral * left_axis[1]
        self.dynamic_place_repositioned.add(key)
        self.box_reposition_resume_state = self.state
        self.box_reposition_in_progress = True
        self._publish_grip(0)
        self.pending_nav_target = target
        self._transition(
            TaskState.NAV_TO_BOX_REPOSITION,
            f"{hand}手放置三次不可达，按实际放置点侧向留20cm补导航一次")
        return True

    def _chest_camera_info_cb(self, message: CameraInfo) -> None:
        if (
            len(message.k) < 6
            or float(message.k[0]) <= 0.0
            or float(message.k[4]) <= 0.0
            or int(message.width) <= 0
            or int(message.height) <= 0
        ):
            return
        with self._lock:
            first = self.chest_intrinsics is None
            self.chest_intrinsics = {
                "fx": float(message.k[0]),
                "fy": float(message.k[4]),
                "cx": float(message.k[2]),
                "cy": float(message.k[5]),
                "width": float(message.width),
                "height": float(message.height),
            }
        if first:
            self.get_logger().info(
                "已接收ZEDXM相机内参: "
                f"topic={self.camera['chest_camera_info_topic']}，"
                f"size={message.width}x{message.height}，"
                f"frame={self.frames['chest_camera']}")

    def _map_point_to_base(
        self, point_map: Sequence[float]
    ) -> Optional[Tuple[float, float, float]]:
        try:
            transform = self.tf_buffer.lookup_transform(
                BASE_FRAME, MAP_FRAME, Time())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            rotated = quaternion_rotate(
                (
                    float(rotation.x),
                    float(rotation.y),
                    float(rotation.z),
                    float(rotation.w),
                ),
                point_map,
            )
            result = (
                rotated[0] + float(translation.x),
                rotated[1] + float(translation.y),
                rotated[2] + float(translation.z),
            )
            return result if all(math.isfinite(value) for value in result) else None
        except Exception as exc:
            self._log_diagnostic_once(
                f"box-place-auto-map-to-base:{self.state_epoch}",
                f"自主放箱目标MAP转BASE_LINK失败: {exc}",
                level="warning",
            )
            return None

    def _compute_autonomous_box_place_center(self):
        """返回BASE_LINK箱体中心及MAP目标；安全高度偏移由交互节点添加一次。"""
        if self.state not in self.BOX_PLACE_STATES:
            return None
        # 实时拟合中心只用于其他导航逻辑，放箱Z必须取轨迹发布时的锁存值。
        if self.box_pick_locked_click_id != self.box_interaction_center_click_id:
            return None
        box_center = self.box_pick_locked_center
        if box_center is None or len(box_center) < 3:
            return None
        box_center_z = float(box_center[2])
        if not math.isfinite(box_center_z):
            return None
        waypoint_name = (
            "A_POINT" if self.state == TaskState.BOX_PLACE_A else "B_POINT")
        navigation_target = dict(
            self.box_place_origin_nav_target
            if self.box_place_origin_nav_target is not None
            else self.pending_nav_target
            if self.pending_nav_target is not None
            else self._waypoint_target(waypoint_name)
        )
        yaw = float(navigation_target["yaw"])
        forward_distance = float(getattr(
            self, "box_place_auto_forward_current_m",
            self.nav_cfg["box_place_auto_forward_m"]))
        map_point = (
            float(navigation_target["x"]) + forward_distance * math.cos(yaw),
            float(navigation_target["y"]) + forward_distance * math.sin(yaw),
            0.0,
        )
        base_xy_point = self._map_point_to_base(map_point)
        if base_xy_point is None:
            return None
        center_base = (base_xy_point[0], base_xy_point[1], box_center_z)
        if not all(math.isfinite(value) for value in center_base):
            return None
        return center_base, map_point

    def _pick_scan_complete_cb(self, message: Bool) -> None:
        if not message.data:
            return
        with self._lock:
            if self.state == TaskState.PICK_OBJECT_2:
                held_count = len(self._held_hands())
                if (
                    bool(self.task_cfg.get("allow_partial_load", False))
                    and held_count == 1
                ):
                    self.cycle_object_count = 1
                    self.target_map_position = None
                    self.target_map_mono = None
                    self._publish_grip(0)
                    self._transition(
                        TaskState.NAV_TO_B,
                        "A点第一件抓取成功，连续两轮扫描未发现第二件，按单件前往B")
                elif held_count != 1:
                    self.get_logger().warning(
                        "忽略第二件扫描完成信号：当前并非恰好一只手持物；"
                        f"holds={self._held_hands()}")
                else:
                    self.get_logger().warning(
                        "第二件扫描为空；V3严格等待两只手都持物")

    # ------------------------------------------------------------------
    # 导航：通过String话题发布带递增ID的JSON命令
    # ------------------------------------------------------------------

    def _waypoint_target(self, name: str) -> Dict[str, float]:
        target = {
            key: float(self.waypoints[name][key])
            for key in ("x", "y", "yaw")
        }
        offset = self.nav_cfg.get("offsets", {}).get(name, {})
        forward = float(offset.get("forward", 0.0))
        left = float(offset.get("left", 0.0))
        yaw = target["yaw"]
        target["x"] += forward * math.cos(yaw) - left * math.sin(yaw)
        target["y"] += forward * math.sin(yaw) + left * math.cos(yaw)
        return target

    def _effective_a_origin(self) -> Tuple[float, float, float]:
        target = self._waypoint_target("A_POINT")
        return target["x"], target["y"], target["yaw"]

    def _compute_dynamic_a_target(
        self, step_forward: float = 0.0, hand: Optional[str] = None,
        lateral_offset_m: Optional[float] = None,
    ) -> Optional[Dict[str, float]]:
        if self.target_map_position is None:
            return None
        ax, ay, yaw = self._effective_a_origin()
        tx, ty = self.target_map_position[:2]
        forward = (math.cos(yaw), math.sin(yaw))
        left_axis = (-math.sin(yaw), math.cos(yaw))
        dx, dy = tx - ax, ty - ay
        lateral = dx * left_axis[0] + dy * left_axis[1]
        offset = float(
            self.active_pick_nav_offset_m
            if lateral_offset_m is None
            else lateral_offset_m)
        if hand == "left":
            sign = 1.0
        elif hand == "right":
            sign = -1.0
        else:
            sign = 1.0 if lateral >= 0.0 else -1.0
        adjusted_lateral = lateral - sign * offset
        return {
            "x": (
                ax + adjusted_lateral * left_axis[0]
                + step_forward * forward[0]
            ),
            "y": (
                ay + adjusted_lateral * left_axis[1]
                + step_forward * forward[1]
            ),
            "yaw": yaw,
        }

    def _enter_navigation(self, waypoint: str) -> None:
        self._publish_grip(0)
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        if waypoint in ("A_POINT", "B_POINT"):
            # 到达新的A/B任务点后重新等待当前箱体检测，不能沿用上一个点的MAP中心。
            self.box_target_map_position = None
            self.box_target_map_mono = None
        # A/B/C始终直接使用配置航点；箱子视觉位置不参与导航目标计算。
        if not (self.box_place_retry_navigation_seq is not None and
                self.pending_nav_target is not None and self.state in (TaskState.NAV_TO_A_WITH_BOX, TaskState.NAV_TO_B_WITH_BOX)):
            self.pending_nav_target = self._waypoint_target(waypoint)
        self._publish_navigation_target(self.pending_nav_target)
        self._ensure_navigation_goal()

    def _enter_box_reposition_navigation(self) -> None:
        """进入箱体侧移导航状态，复用A点导航的话题命令和结果处理。"""
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        if self.pending_nav_target is None:
            self.get_logger().error("箱体侧移导航状态没有待发送目标")
            self.nav_failed = True
            return
        self._publish_navigation_target(self.pending_nav_target)
        self._ensure_navigation_goal()

    def _enter_nav_to_a(self) -> None:
        self._publish_grip(0)
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        if self.pending_nav_target is None:
            dynamic = self._compute_dynamic_a_target(
                hand=self.required_pick_hand)
            self.pending_nav_target = (
                dynamic if dynamic is not None
                else self._waypoint_target("A_POINT")
            )
        self._publish_navigation_target(self.pending_nav_target)
        self._ensure_navigation_goal()

    def _publish_navigation_target(self, target: Dict[str, float]) -> None:
        target_x = float(target["x"])
        target_y = float(target["y"])
        target_yaw = float(target["yaw"])
        publication = (self.state_epoch, target_x, target_y, target_yaw)
        if getattr(self, "_last_navigation_target_publication", None) == publication:
            return
        self._last_navigation_target_publication = publication
        self.nav_target_pub.publish(
            Point(x=target_x, y=target_y, z=0.0))
        self.nav_yaw_pub.publish(Float32(data=target_yaw))
        self._log_diagnostic_once(
            f"nav-target:{self.state_epoch}:{target_x}:{target_y}:{target_yaw}",
            f"发布导航目标点: frame={self.frames['map']}，"
            f"位置=({target_x:.3f},{target_y:.3f})m，"
            f"方向yaw={target_yaw:.3f}rad ({math.degrees(target_yaw):.1f}°)")

    def _ensure_navigation_goal(self) -> None:
        if (
            not self.taskrun_enabled
            or self.navigation_cancelled_by_status
            or self.state not in self.NAVIGATION_STATES
            or self.nav_goal_pending
            or self.nav_succeeded
        ):
            return
        if self.pending_nav_target is None:
            self._log_wait("当前没有待发送的导航目标")
            return
        self._dispatch_navigation_goal(self.pending_nav_target)

    def _dispatch_navigation_goal(
        self, target: Dict[str, float]
    ) -> None:
        self._cancel_navigation()
        self.nav_command_id += 1
        command_id = self.nav_command_id
        self.active_nav_command_id = command_id
        self.nav_command_accepted = False
        self.active_nav_status = 0
        self.last_navigation_memory_pair = None
        self.nav_goal_pending = True
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        self.current_goal_xy = (float(target["x"]), float(target["y"]))
        self.pending_nav_target = dict(target)

        self._publish_navigation_target(target)
        definition = STATE_DEFINITIONS[self.state]
        self.phase_pub.publish(String(data=definition.phase))
        self.status_pub.publish(Int32(data=definition.task_status))

        command = {
            "id": command_id,
            "frame_id": str(self.frames["map"]),
            "x": float(target["x"]),
            "y": float(target["y"]),
            "yaw": float(target["yaw"]),
        }
        payload = json.dumps(
            command, ensure_ascii=False, separators=(",", ":"))
        self.active_nav_command_payload = payload
        self.navigation_goal_pub.publish(String(data=payload))
        self.get_logger().info(
            f"发布导航命令 topic={AUTONOMOUS_NAVIGATION_GOAL_TOPIC}, "
            f"id={command_id}: "
            f"({target['x']:.3f},{target['y']:.3f},"
            f"{target['yaw']:.3f})")

    def _cancel_navigation(self) -> None:
        # 不再直接调用Nav2 Action取消接口。导航端收到更大的命令ID后负责
        # 抢断旧目标；这里仅结束本状态机对旧ID结果的等待。
        self.nav_goal_pending = False
        self.active_nav_command_id = None
        self.active_nav_command_payload = None
        self.nav_success_status_released = False
        self.navigation_cancelled_by_status = False
        self.nav_command_accepted = False
        self.active_nav_status = 0
        self.last_navigation_memory_pair = None

    def _box_alignment_waypoint_name(self) -> str:
        return (
            "A_POINT" if self.state in (
                TaskState.BOX_PICK_EMPTY,
                TaskState.UNLOAD_OBJECT_1,
                TaskState.UNLOAD_OBJECT_2,
                TaskState.LEFT_HAND_PLACE,
                TaskState.RIGHT_HAND_PLACE,
            )
            else "B_POINT"
        )

    def _box_interaction_center_available(self) -> bool:
        return (
            self.box_interaction_center_base is not None
            and self.box_interaction_center_click_id is not None
        )

    def _compute_box_lateral_reposition_target(
        self,
    ) -> Optional[Tuple[Dict[str, float], float, float]]:
        waypoint_name = self._box_alignment_waypoint_name()
        current = dict(
            self.pending_nav_target
            if self.pending_nav_target is not None
            else self._waypoint_target(waypoint_name)
        )
        yaw = float(current["yaw"])
        lateral_error: Optional[float] = None
        # B点物体放置阶段优先使用当前箱体检测的MAP中心；其它搬箱/清箱
        # 阶段优先使用object_obb_track发布的BASE_LINK交互中心。
        if (
            self.state in self.PLACE_STATES | self.DYNAMIC_PLACE_STATES
            and self.box_target_map_position is not None
            and self.box_target_map_mono is not None
            and time.monotonic() - self.box_target_map_mono
            <= BOX_TARGET_MAP_MAX_AGE_S
        ):
            center_map = self.box_target_map_position
            left_axis = (-math.sin(yaw), math.cos(yaw))
            lateral_error = (
                (center_map[0] - current["x"]) * left_axis[0]
                + (center_map[1] - current["y"]) * left_axis[1]
            )
        elif self._box_interaction_center_available():
            center = self.box_interaction_center_base
            if center is not None:
                # Tracker给出的箱体中心在BASE_LINK下，+Y表示机器人左侧；
                # 这里只取左右误差，不改变导航点的前后分量。
                lateral_error = float(center[1])
        if lateral_error is None:
            return None
        if not math.isfinite(lateral_error):
            return None
        direction = 1.0 if lateral_error >= 0.0 else -1.0
        # 侧移距离直接使用箱体在BASE_LINK下的真实横向误差，不再把
        # 小于5cm的误差放大为6cm，避免过度修正和左右摆动。
        move_distance = abs(lateral_error)
        left_axis = (-math.sin(yaw), math.cos(yaw))
        target = {
            "x": current["x"] + direction * move_distance * left_axis[0],
            "y": current["y"] + direction * move_distance * left_axis[1],
            "yaw": yaw,
        }
        return target, lateral_error, move_distance

    def _start_box_lateral_reposition(
        self, failure_count: Optional[int] = None
    ) -> bool:
        trigger_count = (
            self.box_pick_unreachable_events
            if failure_count is None else int(failure_count)
        )
        computed = self._compute_box_lateral_reposition_target()
        waypoint_name = self._box_alignment_waypoint_name()
        if computed is None:
            self._log_diagnostic_once(
                f"box-lateral-reposition-no-center:{self.state_epoch}:"
                f"{trigger_count}",
                f"{waypoint_name}箱体对齐已连续{trigger_count}次不可达，"
                "没有可用的箱体中心(BASE_LINK/MAP)，暂不重定位",
                level="warning",
            )
            return False

        target, lateral_error, move_distance = computed
        resume_state = self.state
        self.box_reposition_count += 1
        reposition_count = self.box_reposition_count
        self.box_reposition_resume_state = resume_state
        self.box_reposition_in_progress = True
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        self.state_command_sent = False
        if self.nav_goal_pending:
            self._cancel_navigation()
        # 结束当前未成功的搬箱尝试，再用新的导航点重新对准箱体。
        self._publish_grip(0)
        self.pending_nav_target = target
        self._transition(
            TaskState.NAV_TO_BOX_REPOSITION,
            f"{waypoint_name}箱体对齐连续{trigger_count}次不可达，"
            "切换到左右重定位导航",
        )
        self._log_diagnostic_once(
            f"box-lateral-reposition:{self.state_epoch}:{reposition_count}",
            f"{waypoint_name}箱体对齐连续{trigger_count}次不可达："
            f"箱体中心左右误差={lateral_error:+.3f}m，"
            f"仅向对应侧移动{move_distance:.3f}m，保持前后位置和yaw不变；"
            "重新导航成功后重新低头寻找箱体",
            level="warning",
        )
        return True

    # ------------------------------------------------------------------
    # 状态进入动作
    # ------------------------------------------------------------------

    def _enter_idle(self) -> None:
        self._publish_grip(0)

    def _enter_pick(self) -> None:
        self._publish_grip(0)
        if self.state in (
            TaskState.UNLOAD_OBJECT_1,
            TaskState.UNLOAD_OBJECT_2,
        ):
            self.unload_pick_unreachable_events = 0
        if self.state == TaskState.UNLOAD_OBJECT_1:
            self.unload_placed_count = 0
            self.unload_return_to_second_after_place = False
            self.unload_grasp_baseline_click_id = None
            self.unload_grasp_active_click_id = None
        if self.state == TaskState.UNLOAD_OBJECT_2:
            # 新一轮目标命令到来前清除上一条选手消息，避免把旧目标的
            # selected_hand 当作本次第二件的选择；基准ID保留上一件最后
            # 已知的抓取命令，当前第二件必须使用更大的click_id。
            self.planner_selected_hand = None
            known_click_ids = tuple(
                click_id for click_id in (
                    self.latest_grasp_click_id,
                    self.last_grasp_context_click_id,
                ) if click_id is not None)
            self.unload_grasp_baseline_click_id = (
                max(known_click_ids) if known_click_ids else None)
            self.unload_grasp_active_click_id = None
            self._log_diagnostic_once(
                f"unload2-baseline:{self.state_epoch}:{self.unload_grasp_baseline_click_id}",
                f"进入UNLOAD_OBJECT_2: click_id基准={self.unload_grasp_baseline_click_id}，"
                f"当前最新Tracker click_id={self.latest_grasp_click_id}，"
                f"holding=right:{self.holding_right},left:{self.holding_left}，"
                f"unload_count={self.unload_placed_count}/{self.cycle_object_count}")
        if self.state in (
            TaskState.PICK_OBJECT_2,
            TaskState.UNLOAD_OBJECT_2,
        ):
            held = self._held_hands()
            self.required_pick_hand = (
                "right" if held == ("left",)
                else "left" if held == ("right",)
                else None
            )
        else:
            self.required_pick_hand = None

    def _reset_pick_nav_offset_adjustment(self) -> None:
        """开始新的A点目标时恢复配置的固定横向偏移。"""
        self.active_pick_nav_offset_m = float(
            self.nav_cfg["target_nav_offset_m"])
        self.a_pick_unreachable_events = 0

    def _start_a_pick_reposition(self, failure_count: int) -> bool:
        """A点初始抓取连续不可达时，按20->15->10cm逐档靠近目标物。"""
        if self.state not in (
            TaskState.PICK_OBJECT_1,
            TaskState.PICK_OBJECT_2,
        ) or self.target_map_position is None:
            return False

        current_offset = float(self.active_pick_nav_offset_m)
        next_offset = next(
            (
                float(candidate)
                for candidate in A_PICK_REPOSITION_OFFSETS_M
                if current_offset > float(candidate) + 1e-6
            ),
            None,
        )
        if next_offset is None:
            return False

        adjusted = self._compute_dynamic_a_target(
            hand=self.required_pick_hand,
            lateral_offset_m=next_offset,
        )
        if adjusted is None:
            return False

        previous_offset = current_offset
        self.active_pick_nav_offset_m = next_offset
        self.a_pick_unreachable_events = 0
        self.nav_a_resume_state = self.state
        self.pending_nav_target = adjusted
        self.target_based = True
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        self.state_command_sent = False
        self._transition(
            TaskState.NAV_TO_A,
            f"A点{self.state.value}连续{failure_count}次不可达，"
            f"导航偏移由{previous_offset * 100.0:.0f}cm缩小到"
            f"{next_offset * 100.0:.0f}cm，向目标物靠近",
        )
        self._log_diagnostic_once(
            f"a-pick-reposition:{self.state_epoch}:{next_offset:.3f}",
            f"A点初始抓取重导航：目标物导航偏移={next_offset * 100.0:.0f}cm；"
            "导航成功并确认站立后返回原抓取状态",
            level="warning",
        )
        return True

    def _enter_place(self) -> None:
        self._publish_grip(0)
        self.object_place_unreachable_events = 0
        self.object_place_waiting_failure_reset = False

    def _enter_box_pick(self) -> None:
        self._publish_grip(0)
        self.box_interaction_center_base = None
        self.box_interaction_center_click_id = None
        self.box_interaction_height_m = None
        self.box_interaction_height_click_id = None
        self.box_target_map_position = None
        self.box_target_map_mono = None
        self.box_pick_retry_waiting_for_clear = False
        self.box_pick_retry_count = 0
        self.box_pick_unreachable_events = 0
        self.box_reposition_in_progress = False
        self.box_reposition_count = 0
        self.box_reposition_resume_state = None
        self.box_pick_verify_resume_state = None
        self.box_pick_verify_started_mono = 0.0
        self.box_pick_verify_failed = False
        self.box_pick_verify_failure_published = False

    def _enter_box_pick_verify(self) -> None:
        # 只在验证状态进入时发送一次grip=0，让头部节点切换到低头检测；
        # 后续失败重试由运控把3_3清成1_1后再回到原BOX_PICK状态。
        self._publish_grip(0)
        self.box_pick_verify_started_mono = time.monotonic()
        self.box_pick_verify_failed = False
        self.box_pick_verify_failure_published = False

    def _latest_box_center_base_for_verify(
        self,
    ) -> Optional[Tuple[float, float, float]]:
        if (
            self.box_target_map_position is None
            or self.box_target_map_mono is None
            or self.box_target_map_mono <= self.box_pick_verify_started_mono
            or time.monotonic() - self.box_target_map_mono
            > BOX_TARGET_MAP_MAX_AGE_S
        ):
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                BASE_FRAME, MAP_FRAME, Time())
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        point_map = self.box_target_map_position
        relative_map = (
            point_map[0] - float(translation.x),
            point_map[1] - float(translation.y),
            point_map[2] - float(translation.z),
        )
        rotated = quaternion_rotate(
            (float(rotation.x), float(rotation.y),
             float(rotation.z), float(rotation.w)),
            relative_map,
        )
        return (
            rotated[0], rotated[1], rotated[2],
        )

    def _publish_box_pick_verification_failure(self) -> None:
        if self.box_pick_verify_failure_published:
            return
        self.box_pick_verify_failure_published = True
        self.box_pick_verify_failed = True
        # 沿用现有/current_task_status接口：0表示当前任务未完成/失败，
        # 不另造一个重复的失败话题。
        self.status_pub.publish(Int32(data=0))
        self._log_diagnostic_once(
            f"box-pick-verification-failed:{self.state_epoch}",
            "搬箱后3_3验证失败：箱体检测中心仍在BASE_LINK身体中心5mm内，"
            "已发布/current_task_status=0，等待运控把双手状态清为1_1",
            level="warning",
        )

    def _finish_box_pick_verification(self) -> None:
        resume = self.box_pick_verify_resume_state
        if resume not in (
            TaskState.NAV_TO_A_WITH_BOX,
            TaskState.NAV_TO_B_WITH_BOX,
        ):
            self.get_logger().error("搬箱3_3验证完成，但没有可恢复的携箱导航状态")
            return
        self.box_pick_verify_resume_state = None
        self.box_pick_verify_started_mono = 0.0
        self.box_pick_verify_failed = False
        self.box_pick_verify_failure_published = False
        self._transition(resume, "搬箱后未发现身体中心附近箱体，确认箱子已搬起")

    def _drive_box_pick_verify(self) -> None:
        if self.box_pick_verify_failed:
            if self.holding_right == 1 and self.holding_left == 1:
                resume = self.box_pick_verify_resume_state
                self.box_pick_verify_resume_state = None
                self.box_pick_verify_started_mono = 0.0
                self.box_pick_verify_failed = False
                self.box_pick_verify_failure_published = False
                if resume in self.BOX_PICK_STATES:
                    self._transition(
                        resume, "运控已将双手状态清为1_1，重新执行搬箱任务")
                else:
                    self.get_logger().error(
                        "搬箱验证失败后收到1_1，但没有可恢复的BOX_PICK状态")
            else:
                self._log_wait(
                    "搬箱验证失败，等待运控把双手3_3清空为1_1后重试")
            return

        if self.holding_right == 1 and self.holding_left == 1:
            self._publish_box_pick_verification_failure()
            return

        center_base = self._latest_box_center_base_for_verify()
        if center_base is not None:
            body_distance = math.hypot(center_base[0], center_base[1])
            if body_distance <= BOX_PICK_VERIFY_BODY_RADIUS_M:
                self._publish_box_pick_verification_failure()
                return
            if self._both_exactly_held():
                self._finish_box_pick_verification()
            else:
                self._log_wait("箱体不在身体中心附近，但仍等待双手3_3确认")
            return

        elapsed = time.monotonic() - self.box_pick_verify_started_mono
        if elapsed >= BOX_PICK_VERIFY_WAIT_S:
            if self._both_exactly_held():
                self._finish_box_pick_verification()
            else:
                self._log_wait(
                    "搬箱验证暂未获得有效箱体中心，等待3_3或1_1状态确认")
            return
        self._log_wait("收到3_3后低头等待箱体检测中心")

    def _enter_box_place(self) -> None:
        self._publish_grip(0)
        if self.state == TaskState.BOX_PLACE_A:
            self.unload_place_targets_map.clear()
        self.box_place_holding_context = self.right_holds and self.left_holds
        self.box_place_target_published = False
        self.box_place_unreachable_count = 0
        self.box_place_waiting_failure_reset = False
        self.box_place_retry_publish_pending = False
        self.box_place_retry_due_mono = None
        self.box_place_sticky_republish = False
        self.box_place_last_command = None
        self.box_place_last_publish_mono = 0.0
        self.box_place_ready_since_mono = None
        waypoint_name = (
            "A_POINT" if self.state == TaskState.BOX_PLACE_A else "B_POINT")
        self.box_place_origin_nav_target = dict(
            self.pending_nav_target
            if self.pending_nav_target is not None
            else self._waypoint_target(waypoint_name)
        )
        self.box_place_auto_forward_current_m = float(
            self.nav_cfg["box_place_auto_forward_m"])

    def _enter_dynamic_place(self) -> None:
        self._publish_grip(0)
        self.dynamic_place_unreachable_events = 0
        self.dynamic_place_waiting_failure_reset = False

    def _enter_hello(self) -> None:
        self._publish_grip(0)
        self.hello_right_armed = self.holding_right != 7
        self.hello_left_armed = self.holding_left != 7
        self._mark_command_sent()
        self._publish_grip(4)

    def _enter_reset(self) -> None:
        self._cancel_navigation()
        self._publish_grip(0)
        self.cycle_id += 1
        self._reset_cycle_context()
        self._transition(
            TaskState.NAV_TO_A,
            f"打招呼完成，立即开始第{self.cycle_id}轮")

    # ------------------------------------------------------------------
    # 状态成功检查与正常转移
    # ------------------------------------------------------------------

    def _drive_idle(self) -> None:
        self._transition(TaskState.NAV_TO_A, "立即开始A点导航")

    def _drive_navigation(self) -> None:
        if not self.taskrun_enabled:
            self._log_wait("收到/taskrun=0，暂停当前导航命令发送")
            return
        if self.navigation_cancelled_by_status:
            self._log_wait(
                "当前导航回执status=5已取消，不重发同一个导航点；"
                "等待taskrun从0切换为1或进入新的导航状态"
            )
            return
        if self.nav_failed:
            if self.state == TaskState.NAV_TO_BOX_REPOSITION:
                self.get_logger().warning(
                    f"箱体左右重定位导航失败 status={self.nav_result_status}，"
                    "重新发送当前侧移目标")
            else:
                self.get_logger().warning(
                    f"导航失败 status={self.nav_result_status}，"
                    "重新发送同一个配置航点目标")
            self.nav_failed = False
            self.nav_goal_pending = False
            self._ensure_navigation_goal()
            return
        self._ensure_navigation_goal()
        if not self.nav_succeeded:
            if self.nav_goal_pending:
                self._log_wait(
                    "等待当前导航命令的成功结果；"
                    f"id={self.active_nav_command_id}")
            else:
                self._log_wait("当前导航目标尚未发布到导航命令话题")
            return
        # 当前导航ID成功后直接发布task_status=0，让command_manager停止
        # 持续维持导航模式；不再执行MAP->BASE_LINK的XY容差二次判断。
        if not self.nav_success_status_released:
            self.nav_success_status_released = True
            self.status_pub.publish(Int32(data=0))
            self._log_diagnostic_once(
                f"navigation-success-status-released:"
                f"{self.state_epoch}:{self.active_nav_command_id}",
                "当前导航ID已成功：已发布/current_task_status=0，"
                "不执行XY容差二次判断，释放导航模式并等待机器人站立",
            )
        if not self._robot_standing():
            self._log_wait(
                "导航已成功且task_status已置0，仍等待机器人站立；"
                f"locomotion_mode={self._locomotion_mode()}")
            return

        if self.state == TaskState.NAV_TO_BOX_REPOSITION:
            resume = self.box_reposition_resume_state
            self.box_reposition_resume_state = None
            if resume not in self.BOX_ALIGNMENT_RESUME_STATES:
                self.get_logger().error(
                    "箱体左右重定位导航成功，但没有可恢复的箱体任务状态")
                self.box_reposition_in_progress = False
                self.nav_succeeded = False
                return
            self._log_diagnostic_once(
                f"box-lateral-reposition-success:{self.state_epoch}:"
                f"{self.box_reposition_count}",
                "补充导航成功并确认站立，返回原交互任务",
            )
            self.box_reposition_in_progress = False
            self.nav_succeeded = False
            self.nav_failed = False
            self.nav_goal_pending = False
            self._transition(resume, "补充导航完成并确认站立，恢复原交互任务")
        elif self.state == TaskState.NAV_TO_A:
            resume = self.nav_a_resume_state
            self.nav_a_resume_state = None
            if resume is not None:
                self._transition(resume, "A点重定位完成并确认站立")
            else:
                self._transition(
                    TaskState.PICK_OBJECT_1,
                    "到达A点、导航成功并确认站立")
        elif self.state == TaskState.NAV_TO_B:
            held_count = len(self._held_hands())
            if self.cycle_object_count not in (1, 2):
                self._log_wait("已到B并站立，但本轮实际物体数量尚未确定")
                return
            if held_count != self.cycle_object_count:
                self._log_wait(
                    f"已到B并站立，等待本轮{self.cycle_object_count}件物体仍由手持有；"
                    f"当前持物手数={held_count}")
                return
            self._transition(
                TaskState.PLACE_OBJECT_1,
                f"携{self.cycle_object_count}件到达B并确认站立")
        elif self.state in (TaskState.NAV_TO_A_WITH_BOX, TaskState.NAV_TO_B_WITH_BOX):
            at_a = self.state == TaskState.NAV_TO_A_WITH_BOX
            retry_seq = self.box_place_retry_navigation_seq
            if (retry_seq is not None and self.holding_seq > retry_seq
                    and self._both_free()):
                # 重新站位期间人工放箱也必须能够推进，不能困在持箱导航状态。
                self.box_place_retry_navigation_seq = None
                self.box_place_holding_context = False
                self._publish_grip(0)
                if at_a:
                    self.target_map_position = None
                    self.target_map_mono = None
                self._transition(
                    TaskState.UNLOAD_OBJECT_1 if at_a else TaskState.NAV_TO_C,
                    "放箱重导航已到位并站立，新的双手空闲反馈确认人工放箱完成")
                return
            if not (self.right_holds and self.left_holds):
                self._log_wait("已到位并站立，等待双手持箱上下文后重新放箱")
                return
            self.box_place_retry_navigation_seq = None
            self._transition(
                TaskState.BOX_PLACE_A if at_a else TaskState.BOX_PLACE_B,
                "持箱到位并站立，按双手持物上下文进入放箱（6/8继承此前状态）")
        elif self.state == TaskState.NAV_TO_C:
            if not self._both_free():
                self._log_wait("已到C并站立，等待双手空闲后打招呼")
                return
            self._transition(
                TaskState.HELLO,
                "C点导航成功、机器人站立且MAP下XY位置确认到位")

    def _pick_target_fresh(self) -> bool:
        return (
            self.target_map_mono is not None
            and time.monotonic() - self.target_map_mono
            <= float(self.task_cfg["target_fresh_s"])
        )

    def _drive_pick(self) -> None:
        if self.state == TaskState.UNLOAD_OBJECT_1 and not self._check_action_position():
            return
        held_count = len(self._held_hands())
        if self.state in (
            TaskState.PICK_OBJECT_1,
            TaskState.UNLOAD_OBJECT_1,
        ) and held_count == 1 and self._post_command_holding_received():
            acquired = self.last_acquired_hand or self._held_hands()[0]
            self.first_pick_hand = acquired
            if self.state == TaskState.UNLOAD_OBJECT_1:
                if self.cycle_object_count == 1:
                    next_state = (
                        TaskState.LEFT_HAND_PLACE
                        if acquired == "left"
                        else TaskState.RIGHT_HAND_PLACE
                    )
                    reason = (
                        f"箱内单件由规划端选择的{acquired}手取出，"
                        "直接进入该手动态箱外放置")
                else:
                    next_state = TaskState.UNLOAD_OBJECT_2
                    reason = f"箱内第一件由{acquired}手取出"
            else:
                self.cycle_object_count = 1
                if self.task_cfg["required_object_count"] == 1:
                    next_state = TaskState.NAV_TO_B
                    reason = (
                        f"A点第一件由{acquired}手抓取成功；"
                        "配置为1件，直接前往B点")
                else:
                    self._reset_pick_nav_offset_adjustment()
                    next_state = TaskState.PICK_OBJECT_2
                    reason = f"A点第一件由{acquired}手抓取成功，继续尝试第二件"
            # 第一件完成后清掉它的坐标，第二件必须来自新一轮扫描。
            self.target_map_position = None
            self.target_map_mono = None
            self._publish_grip(0)
            self._transition(next_state, reason)
            return

        if (
            self.state == TaskState.UNLOAD_OBJECT_2
            and self.unload_placed_count > 0
            and held_count == 1
            and self._post_command_holding_received()
        ):
            acquired = self.last_acquired_hand or self._held_hands()[0]
            self._publish_grip(0)
            self._transition(
                TaskState.LEFT_HAND_PLACE
                if acquired == "left" else TaskState.RIGHT_HAND_PLACE,
                f"箱内第二件已由{acquired}手取出；前一件已先放置，直接放置第二件")
            return

        if self.state in (
            TaskState.PICK_OBJECT_2,
            TaskState.UNLOAD_OBJECT_2,
        ) and self._both_exactly_held() and self._post_command_holding_received():
            if self.state == TaskState.UNLOAD_OBJECT_2:
                self._publish_grip(0)
                self._transition(
                    TaskState.LEFT_HAND_PLACE,
                    "箱内两件已分别由左右手取出")
            else:
                self.cycle_object_count = 2
                self._publish_grip(0)
                self._transition(
                    TaskState.NAV_TO_B,
                    "A点两只手均抓取成功")
            return

        if self.state_command_sent:
            self._log_wait("已发送grip=2，等待抓取后的双手状态反馈")
            return
        settle_remaining = self.pick_command_not_before_mono - time.monotonic()
        if settle_remaining > 0.0:
            self._log_wait(
                f"已确认站立，抓取前稳定中；剩余{settle_remaining:.1f}s",
                every_s=0.5)
            return
        if not self._pick_target_fresh():
            age_s = (
                -1.0 if self.target_map_mono is None
                else time.monotonic() - self.target_map_mono
            )
            self._log_wait(
                f"等待新鲜 /target_map_3d；当前目标年龄={age_s:.2f}s")
            return
        if self.state in (
            TaskState.PICK_OBJECT_1,
            TaskState.UNLOAD_OBJECT_1,
        ) and not self._both_free():
            self._log_wait("等待双手空闲后发送grip=2抓第一件")
            return
        if self.state in (
            TaskState.PICK_OBJECT_2,
            TaskState.UNLOAD_OBJECT_2,
        ):
            held = self._held_hands()
            if self.state == TaskState.UNLOAD_OBJECT_2 and self.unload_placed_count > 0:
                if held:
                    self._log_wait("等待上一件已完全放下后再抓箱内第二件")
                    return
                # 上一件已提前放置时，第二件允许从双手空闲开始；交互
                # 节点会按当前箱内边缘规则重新选择手。
                self.required_pick_hand = None
            else:
                if len(held) != 1:
                    self._log_wait("等待恰好一只手持物后发送grip=2抓第二件")
                    return
                self.required_pick_hand = (
                    "right" if held[0] == "left" else "left")
        self._mark_command_sent()
        self._publish_grip(2)

    def _drive_place(self) -> None:
        if (
            self.state == TaskState.PLACE_OBJECT_1
            and self.cycle_object_count == 1
            and self._both_free()
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            self._transition(
                TaskState.BOX_PICK_FULL,
                "本轮单件已放入箱子，双手空闲")
            return
        if (
            self.state == TaskState.PLACE_OBJECT_1
            and self.cycle_object_count == 2
            and len(self._held_hands()) == 1
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            self._transition(
                TaskState.PLACE_OBJECT_2,
                "第一件已放入箱子")
            return
        if (
            self.state == TaskState.PLACE_OBJECT_2
            and self._both_free()
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            self._transition(
                TaskState.BOX_PICK_FULL,
                "两件均已反馈放入箱子，双手空闲")
            return
        if self.state_command_sent:
            self._log_wait("已发送grip=3，等待放置后的双手状态反馈")
            return
        expected_held = (
            self.cycle_object_count
            if self.state == TaskState.PLACE_OBJECT_1
            else 1
        )
        if expected_held not in (1, 2):
            self._log_wait("本轮实际物体数量尚未确定，暂不发送放置指令")
            return
        if len(self._held_hands()) != expected_held:
            self._log_wait(
                f"等待{expected_held}只手持物后发送grip=3放入箱子")
            return
        if not self._check_action_position():
            return
        self._mark_command_sent()
        self._publish_grip(3)

    def _drive_box_pick(self) -> None:
        # 真实双手3_3反馈优先级高于“不可达后左右重定位”。机械臂可能已经
        # 被人工抬起，或外部控制器已经完成搬箱；此时不能继续等待一次
        # 与实际动作无关的左右导航。只允许在当前箱体抓取动作之后的新
        # 反馈触发，避免把进入状态前的旧3_3误判成成功。
        can_accept_new_box = (
            self.state == TaskState.BOX_PICK_FULL
            or (
                self.state == TaskState.BOX_PICK_EMPTY
                and self.cycle_object_count in (1, 2)
                and self._unload_complete()
            )
        )
        if can_accept_new_box and self._new_box_holding_feedback():
            self.nav_failed = False
            self.nav_succeeded = False
            self.nav_goal_pending = False
            self.state_command_sent = False
            next_state = (
                TaskState.NAV_TO_A_WITH_BOX
                if self.state == TaskState.BOX_PICK_FULL
                else TaskState.NAV_TO_B_WITH_BOX
            )
            self.box_pick_verify_resume_state = next_state
            label = "满箱" if self.state == TaskState.BOX_PICK_FULL else "空箱"
            reason = (
                f"收到新的3_3双手持{label}反馈，先低头确认箱体是否仍在身体附近"
            )
            self._transition(TaskState.BOX_PICK_VERIFY, reason)
            return

        if (
            self.state == TaskState.BOX_PICK_EMPTY
            and self.cycle_object_count in (1, 2)
            and not self._unload_complete()
        ):
            if self.unload_placed_count < self.cycle_object_count:
                self._log_wait(
                    f"箱内物体尚未全部放到箱外：已完成{self.unload_placed_count}/"
                    f"{self.cycle_object_count}件，暂不发送grip=10搬空箱")
            else:
                self._log_wait(
                    f"清箱计数异常：箱外放置{self.unload_placed_count}件，"
                    f"本轮应为{self.cycle_object_count}件，暂不发送grip=10")
            return
        if self.state == TaskState.BOX_PICK_EMPTY and not self._both_ready_for_box_pick():
            self._log_wait(
                "箱内物体数量已经清空，但双手尚未处于可重新抓箱状态；"
                "只允许明确空手1/7或空手上下文中的8，当前状态6必须等待退出")
            return
        if (
            self._both_exactly_held()
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            next_state = (
                TaskState.NAV_TO_A_WITH_BOX
                if self.state == TaskState.BOX_PICK_FULL
                else TaskState.NAV_TO_B_WITH_BOX
            )
            label = "满箱" if self.state == TaskState.BOX_PICK_FULL else "空箱"
            self._transition(next_state, f"双手持{label}成功")
            return
        if self.state_command_sent:
            if self._both_exactly_held():
                self._log_wait(
                    "已看到 right=3,left=3，但这是发送 grip=10 前的旧反馈；"
                    "仍需等待一次发送后的新反馈确认")
            elif self._both_free():
                self._log_wait(
                    "已发送 grip=10，但双手仍为自由状态（期望 right=3,left=3）；"
                    "当前尚未确认机械臂完成搬箱。轨迹点击/轨迹就绪不触发本状态跳转，"
                    "只有 /manipulation_holding_info 反馈为 3_3 才会进入下一导航阶段")
            else:
                self._log_wait(
                    "已发送 grip=10，双手状态尚未同时为 3_3；"
                    "继续等待 /manipulation_holding_info 的双手持箱确认")
            return
        if not self._both_ready_for_box_pick():
            self._log_wait(
                "尚未发送 grip=10：需要确认双手持物上下文均为空；"
                "1/7→6→8按空手处理，3→6→8仍按持物处理")
            return
        if not self._check_action_position():
            return
        if self.holding_right == 8 and self.holding_left == 8:
            self.get_logger().warning(
                "双手当前为8,8，且进入不可达前的上下文均为空手，"
                "允许重新发送grip=10")
        self._mark_command_sent()
        self._publish_grip(10)
        label = "满箱" if self.state == TaskState.BOX_PICK_FULL else "空箱"
        self.get_logger().info(
            f"已请求抓取{label}: grip=10 已发送；期望后续收到新的 "
            "/manipulation_holding_info=3_3。收到轨迹就绪或重复点击仅说明规划链路，"
            "不会使本状态机自动进入导航。")

    def _drive_box_place(self) -> None:
        box_place_state = self.state
        if box_place_state not in self.BOX_PLACE_STATES:
            return
        # 手动放箱兜底：BOX_PLACE状态本身就表示上一阶段已经确认双手持箱，
        # 之后只要收到本轮新的双手空闲反馈，就说明箱子确实已经被放下。
        # 不能要求post-command holding，也不能再依赖box_place_holding_context，
        # 即使轨迹触发或下游执行异常，也允许人工放箱后的新空闲反馈推进流程。
        manual_release_confirmed = (
            self._both_free()
            and self.holding_seq > self.command_holding_seq
        )
        if manual_release_confirmed:
            self._publish_grip(0)
            self.box_place_holding_context = False
            if box_place_state == TaskState.BOX_PLACE_A:
                self.target_map_position = None
                self.target_map_mono = None
                self._transition(
                    TaskState.UNLOAD_OBJECT_1,
                    "收到新的双手空闲反馈，确认手动放箱完成，开始清空A点箱内物体")
            else:
                self._transition(
                    TaskState.NAV_TO_C,
                    "收到新的双手空闲反馈，确认手动放箱完成，前往C点")
            return

        if (
            self._both_free()
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            if box_place_state == TaskState.BOX_PLACE_A:
                # 箱子放到A以后必须重新扫描箱内物体，不能沿用装箱前目标。
                self.target_map_position = None
                self.target_map_mono = None
                self.box_place_holding_context = False
                self._transition(
                    TaskState.UNLOAD_OBJECT_1,
                    "满箱已在A放下并确认双手空闲")
            else:
                self.box_place_holding_context = False
                self._transition(
                    TaskState.NAV_TO_C,
                    "空箱已在B放下并确认双手空闲")
            return
        if self.box_place_retry_publish_pending:
            now_mono = time.monotonic()
            retry_due = self.box_place_retry_due_mono
            if retry_due is not None and now_mono < retry_due:
                self._log_wait(
                    f"自主放箱不可达重试等待{retry_due - now_mono:.1f}s，"
                    "暂不发布下一组三维中心和触发像素")
                return
            if self._publish_box_place_signal(force=True):
                self.box_place_retry_publish_pending = False
                self.box_place_retry_due_mono = None
            else:
                self.box_place_retry_due_mono = (
                    time.monotonic() +
                    float(self.nav_cfg["box_place_retry_delay_s"]))
            return
        if self.box_place_sticky_republish:
            self._republish_last_box_place_target_if_due()
            self._log_wait(
                "自主放箱达到最大不可达次数，停留BOX_PLACE并持续重发轨迹触发信号")
            return
        if self.state_command_sent:
            self._log_wait("已发送grip=11，等待放箱后的双手空闲反馈")
            return
        if not (self.right_holds and self.left_holds):
            self.box_place_ready_since_mono = None
            self._log_wait("等待双手持箱后发送grip=11放箱子")
            return
        now_mono = time.monotonic()
        if self.box_place_ready_since_mono is None:
            self.box_place_ready_since_mono = now_mono
            self._log_wait(
                f"双手持箱条件已满足，先稳定等待{BOX_PLACE_READY_WAIT_S:.1f}秒"
                "后发布放箱目标和grip=11")
            return
        ready_elapsed = now_mono - self.box_place_ready_since_mono
        if ready_elapsed < BOX_PLACE_READY_WAIT_S:
            return
        if not self._publish_box_place_signal():
            # 目标计算失败时不把之前的等待时间带到下一次成功计算，
            # 让目标重新可用后再次连续稳定等待1秒。
            self.box_place_ready_since_mono = None
            return
        self.box_place_ready_since_mono = None
        self._mark_command_sent()
        self._publish_grip(11)

    def _publish_box_place_signal(self, force: bool = False) -> bool:
        if self.box_place_target_published and not force:
            return True

        # 三维中心首次计算后锁定；每次成功生成新触发信号时先发布中心，
        # 再发布Point格式的自主像素触发，交互节点忽略该Point的数值。
        if self.box_place_last_command is None or not force:
            computed = self._compute_autonomous_box_place_center()
            if computed is None:
                self._log_wait("自主放箱暂未生成中心：等待本次点击的搬箱轨迹锁定高度和MAP/BASE_LINK坐标变换")
                return False
            center_base, _ = computed
            command = PointStamped()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = BASE_FRAME
            command.point = Point(x=float(center_base[0]), y=float(center_base[1]),
                                  z=float(center_base[2]))
            self.box_place_last_command = command
        command = self.box_place_last_command
        self.box_place_auto_center_pub.publish(command)
        self.box_place_auto_target_base_pub.publish(command)
        self.box_place_auto_command_pub.publish(Point(x=0.0, y=0.0, z=0.0))
        self.box_place_last_command = command
        self.box_place_last_publish_mono = time.monotonic()
        self.box_place_target_published = True
        self._log_diagnostic_once(
            f"box-place-autonomous-signal:{self.state_epoch}:"
            f"{self.box_place_unreachable_count}",
            f"📦 已发布自主放箱三维中心 {BOX_PLACE_AUTO_CENTER_TOPIC}，"
            f"并发布一次触发 {BOX_PLACE_AUTO_COMMAND_TOPIC}；"
            f"BASE_LINK=({command.point.x:.3f},{command.point.y:.3f},{command.point.z:.3f})m，任务号10，"
            "交互节点将按当前导航点yaw对齐箱体",
        )
        return True

    def _restart_box_place_navigation(self) -> None:
        """达到配置的不可达次数后，返回本轮原导航目标重新站位。"""
        self.box_place_retry_navigation_seq = self.holding_seq
        if self.state == TaskState.BOX_PLACE_A:
            resume_state = TaskState.NAV_TO_A_WITH_BOX
            waypoint_name = "A_POINT"
        else:
            resume_state = TaskState.NAV_TO_B_WITH_BOX
            waypoint_name = "B_POINT"
        self.pending_nav_target = dict(
            self.box_place_origin_nav_target
            if self.box_place_origin_nav_target is not None
            else self._waypoint_target(waypoint_name)
        )
        self.box_place_target_published = False
        self.box_place_retry_publish_pending = False
        self.box_place_retry_due_mono = None
        self.box_place_sticky_republish = False
        self.box_place_last_command = None
        self.box_place_last_publish_mono = 0.0
        self.box_place_ready_since_mono = None
        self.box_place_auto_forward_current_m = float(
            self.nav_cfg["box_place_auto_forward_m"])
        self.nav_succeeded = False
        self.nav_failed = False
        self.nav_result_status = None
        self.state_command_sent = False
        self._transition(
            resume_state,
            f"{waypoint_name}放箱连续{self.nav_cfg['box_place_max_unreachable']}次不可达，返回原导航点重新定位；"
            f"重新到位后从{self.box_place_auto_forward_current_m * 100:.0f}cm基准重新尝试",
        )

    def _handle_box_place_unreachable(self, right: int, left: int) -> None:
        self.box_place_unreachable_count += 1
        count = self.box_place_unreachable_count
        maximum = int(self.nav_cfg["box_place_max_unreachable"])
        if count < maximum:
            previous_forward = float(self.box_place_auto_forward_current_m)
            backoff = float(self.nav_cfg["box_place_auto_backoff_m"])
            self.box_place_auto_forward_current_m = max(
                0.0, previous_forward - backoff)
            self.box_place_target_published = False
            self.box_place_retry_publish_pending = True
            self.box_place_retry_due_mono = (
                time.monotonic() +
                float(self.nav_cfg["box_place_retry_delay_s"]))
            self.box_place_last_command = None
            self.box_place_last_publish_mono = 0.0
            self.get_logger().warning(
                f"📦 自主放箱第{count}/{maximum}次不可达"
                f"(right={right},left={left})：前向距离由"
                f"{previous_forward * 100.0:.0f}cm退回"
                f"{self.box_place_auto_forward_current_m * 100.0:.0f}cm，"
                f"等待{self.nav_cfg['box_place_retry_delay_s']:.1f}s后重新生成自主放箱三维中心、"
                "触发像素和轨迹")
            return

        self.box_place_retry_publish_pending = False
        self.box_place_sticky_republish = False
        self.get_logger().error(
            f"📦 自主放箱第{count}/{maximum}次仍不可达"
            f"(right={right},left={left})：返回原{('A' if self.state == TaskState.BOX_PLACE_A else 'B')}点重新导航")
        self._restart_box_place_navigation()

    def _republish_last_box_place_target_if_due(
        self, force: bool = False
    ) -> None:
        if self.box_place_last_command is None:
            self.box_place_target_published = False
            self.box_place_retry_publish_pending = True
            return
        now_mono = time.monotonic()
        interval = float(self.nav_cfg["box_place_republish_interval_s"])
        if not force and now_mono - self.box_place_last_publish_mono < interval:
            return
        self.box_place_auto_center_pub.publish(self.box_place_last_command)
        self.box_place_auto_target_base_pub.publish(self.box_place_last_command)
        self.box_place_last_publish_mono = now_mono
        self._log_diagnostic_once(
            f"box-place-sticky-republish:{self.state_epoch}:"
            f"{self.box_place_unreachable_count}",
            "🔁 自主放箱达到最大不可达次数：开始持续重发同一个BASE_LINK三维中心，"
            f"话题={BOX_PLACE_AUTO_CENTER_TOPIC}",
            level="warning",
        )

    def _drive_dynamic_place(self) -> None:
        if self._unload_complete():
            if self._both_ready_for_box_pick():
                self._publish_grip(0)
                self._transition(
                    TaskState.BOX_PICK_EMPTY,
                    f"已按计数完成箱外放置{self.unload_placed_count}/"
                    f"{self.cycle_object_count}件，且双手确认空闲，开始搬空箱")
            else:
                self._log_wait(
                    f"已按计数完成箱外放置{self.unload_placed_count}/"
                    f"{self.cycle_object_count}件，等待双手确认空闲")
            return
        expected = (
            "left"
            if self.state == TaskState.LEFT_HAND_PLACE
            else "right"
        )
        expected_holds = (
            self.left_holds if expected == "left" else self.right_holds
        )
        expected_raw = (
            self.holding_left if expected == "left" else self.holding_right
        )
        if self.cycle_object_count == 1:
            other_hand_valid = self._both_free()
        elif self.unload_return_to_second_after_place:
            # 贴边强制选中了当前持物手：这里的目标是先释放这一只手，
            # 另一只手本来就应当空闲，不能沿用双手搬运时的判断条件。
            other_hand_valid = self._both_free()
        elif (
            self.cycle_object_count in (1, 2)
            and self.unload_placed_count == self.cycle_object_count - 1
        ):
            # 前一件已经先放到箱外、当前只剩一件待放物体时，另一只手
            # 本来就应该是空闲的；但必须等当前最后一件也释放后才能完成清箱。
            other_hand_valid = self._both_free()
        else:
            other_hand_valid = (
                self.right_holds
                if expected == "left"
                else self._both_free()
            )
        if (
            not expected_holds
            and self._is_free_state(expected_raw)
            and other_hand_valid
            and self._post_command_holding_received()
        ):
            self._publish_grip(0)
            self.unload_placed_count += 1
            if self.unload_return_to_second_after_place:
                self.unload_return_to_second_after_place = False
                self.get_logger().info(
                    f"已完成箱外放置{self.unload_placed_count}/"
                    f"{self.cycle_object_count}件；回到UNLOAD_OBJECT_2继续抓剩余物体")
                self._transition(
                    TaskState.UNLOAD_OBJECT_2,
                    "强制同手冲突已解除，当前手已释放，重新抓箱内第二件")
                return
            if self._unload_complete():
                if self._both_ready_for_box_pick():
                    self._transition(
                        TaskState.BOX_PICK_EMPTY,
                        f"已按计数完成箱外放置{self.unload_placed_count}/"
                        f"{self.cycle_object_count}件，且双手确认空闲，开始搬空箱")
                else:
                    self._log_wait(
                        f"已按计数完成箱外放置{self.unload_placed_count}/"
                        f"{self.cycle_object_count}件，等待双手确认空闲")
                return
            if self.state == TaskState.LEFT_HAND_PLACE:
                self._transition(
                    TaskState.RIGHT_HAND_PLACE,
                    "左手物体已放到放箱终点外移三维点，继续放置剩余物体")
            else:
                self._transition(
                    TaskState.LEFT_HAND_PLACE,
                    "右手物体已放到放箱终点外移三维点，继续放置剩余物体")
            return
        if self.state_command_sent:
            self._log_wait(
                f"已发送grip=3到{expected}手动态箱外放置点，等待该手释放反馈")
            return
        if not expected_holds:
            self._log_wait(f"等待{expected}手持物后发送动态放置指令")
            return
        if not self._check_action_position():
            return
        self._mark_command_sent()
        self._publish_grip(3)

    def _drive_hello(self) -> None:
        if self.state_command_sent:
            if self.holding_right != 7:
                self.hello_right_armed = True
            if self.holding_left != 7:
                self.hello_left_armed = True
        if (
            self._post_command_holding_received()
            and (
                (self.hello_right_armed and self.holding_right == 7)
                or (self.hello_left_armed and self.holding_left == 7)
            )
        ):
            self._publish_grip(0)
            self._transition(
                TaskState.RESET,
                "收到grip=4之后的状态7反馈，打招呼完成")
            return
        if self.state_command_sent:
            self._log_wait("已发送grip=4，等待状态7打招呼反馈")

    def _drive_reset(self) -> None:
        pass

    # ------------------------------------------------------------------
    # 不可达处理与动态放置协议
    # ------------------------------------------------------------------

    def _handle_pick_unreachable(self, hand: str) -> None:
        failed_state = self.state
        self.required_pick_hand = hand
        if self.nav_goal_pending:
            self._cancel_navigation()
        self.pending_nav_target = None
        self.nav_a_resume_state = None
        self.nav_failed = False
        self.nav_succeeded = False
        self.state_command_sent = False

        # 未触发A点初始抓取重导航时，每一轮新的状态6只会进入本函数一次。
        # 明确发送0形成复位边沿，随后立即发送2，让头部节点重新选择
        # 并点击一次物体；达到最小10cm档位后也沿用这个回退路径。
        self._publish_grip(0)
        self._mark_command_sent()
        self._publish_grip(2)
        self._log_diagnostic_once(
            f"pick-unreachable-reselect:{self.state_epoch}:"
            f"{self.holding_seq}:{hand}",
            f"抓取阶段{failed_state.value}收到新鲜不可达"
            f"(right={self.holding_right},left={self.holding_left})；"
            f"已为{hand}手发布一次grip=0→2，重新选择并点击物体",
            level="warning",
        )

    def _reset_cycle_context(self) -> None:
        self._publish_grip(0)
        self.required_pick_hand = None
        self.first_pick_hand = None
        self.cycle_object_count = 0
        self.box_place_retry_navigation_seq = None
        self.last_successful_nav_target = None
        self.action_position_checked_state = None
        self.unload_place_targets_map.clear()
        self.dynamic_place_repositioned.clear()
        self.dynamic_place_unreachable_events = 0
        self.dynamic_place_waiting_failure_reset = False
        self.unload_placed_count = 0
        self.unload_return_to_second_after_place = False
        self.planner_selected_hand = None
        self.unload_grasp_baseline_click_id = None
        self.unload_grasp_active_click_id = None
        self._diagnostic_log_keys.clear()
        self.target_based = False
        self._reset_pick_nav_offset_adjustment()
        self.target_map_position = None
        self.target_map_mono = None
        self.box_interaction_center_base = None
        self.box_interaction_center_click_id = None
        self.box_interaction_height_m = None
        self.box_interaction_height_click_id = None
        self.box_target_map_position = None
        self.box_target_map_mono = None
        self.box_pick_retry_waiting_for_clear = False
        self.box_pick_retry_count = 0
        self.box_pick_unreachable_events = 0
        self.box_reposition_in_progress = False
        self.box_reposition_count = 0
        self.box_reposition_resume_state = None
        self.box_pick_verify_resume_state = None
        self.box_pick_verify_started_mono = 0.0
        self.box_pick_verify_failed = False
        self.box_pick_verify_failure_published = False
        self.unload_pick_unreachable_events = 0
        self.object_place_unreachable_events = 0
        self.object_place_waiting_failure_reset = False
        self.pending_nav_target = None
        self.nav_a_resume_state = None


def run_self_test(
    settings_path: str,
    auto_settings_path: str = DEFAULT_AUTO_SETTINGS_PATH,
) -> int:
    config = load_settings_config(settings_path, auto_settings_path)
    validate_config(config)
    assert set(STATE_DEFINITIONS) == set(TaskState)
    assert TaskState.NAV_TO_BOX_REPOSITION in AutoNavigationV3.NAVIGATION_STATES
    assert {
        TaskState.UNLOAD_OBJECT_1,
        TaskState.UNLOAD_OBJECT_2,
        TaskState.PLACE_OBJECT_1,
        TaskState.PLACE_OBJECT_2,
    } <= AutoNavigationV3.BOX_ALIGNMENT_RESUME_STATES
    assert STATE_DEFINITIONS[TaskState.NAV_TO_BOX_REPOSITION].phase == "BOX_PICK"
    assert STATE_DEFINITIONS[TaskState.NAV_TO_BOX_REPOSITION].task_status == 1
    assert NOMINAL_SEQUENCE[0] == TaskState.IDLE
    assert NOMINAL_SEQUENCE[-1] == TaskState.NAV_TO_A
    assert AutoNavigationV3.PICK_STATES == {
        TaskState.PICK_OBJECT_1,
        TaskState.PICK_OBJECT_2,
        TaskState.UNLOAD_OBJECT_1,
        TaskState.UNLOAD_OBJECT_2,
    }
    assert AutoNavigationV3.parse_holding_info("3_1") == (3, 1)
    assert AutoNavigationV3.parse_holding_info("0_7") == (1, 7)
    assert quaternion_rotate((0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 3.0)) == (
        1.0, 2.0, 3.0)
    counter = AutoNavigationV3.__new__(AutoNavigationV3)
    counter.cycle_object_count = 1
    counter.unload_placed_count = 0
    assert not counter._unload_complete()
    counter.unload_placed_count = 1
    assert counter._unload_complete()
    counter.cycle_object_count = 2
    counter.unload_placed_count = 1
    assert not counter._unload_complete()
    counter.unload_placed_count = 2
    assert counter._unload_complete()
    hand_context = AutoNavigationV3.__new__(AutoNavigationV3)
    hand_context.right_last_definitive_state = 1
    hand_context.left_last_definitive_state = 1
    hand_context.holding_right = 1
    hand_context.holding_left = 8
    assert hand_context._both_ready_for_box_pick()
    hand_context.left_last_definitive_state = 3
    assert not hand_context._both_ready_for_box_pick()
    nav = config["navigation"]
    assert int(config["task"]["required_object_count"]) in (1, 2)
    assert float(nav["target_nav_offset_m"]) >= 0.0
    assert int(nav["unload_pick_reposition_failures"]) >= 1
    assert int(nav["object_place_reposition_failures"]) >= 1
    assert int(nav["box_pick_reposition_failures"]) >= 1
    assert "box_pick_forward_step_m" not in nav
    geometry_probe = AutoNavigationV3.__new__(AutoNavigationV3)
    geometry_probe.nav_cfg = nav
    geometry_probe.waypoints = nav["waypoints"]
    for waypoint_name in ("A_POINT", "B_POINT"):
        raw = nav["waypoints"][waypoint_name]
        offsets = nav["offsets"][waypoint_name]
        yaw = float(raw["yaw"])
        expected_x = (
            float(raw["x"])
            + float(offsets["forward"]) * math.cos(yaw)
            - float(offsets["left"]) * math.sin(yaw)
        )
        expected_y = (
            float(raw["y"])
            + float(offsets["forward"]) * math.sin(yaw)
            + float(offsets["left"]) * math.cos(yaw)
        )
        actual = geometry_probe._waypoint_target(waypoint_name)
        assert math.isclose(actual["x"], expected_x, abs_tol=1e-9)
        assert math.isclose(actual["y"], expected_y, abs_tol=1e-9)
        assert math.isclose(actual["yaw"], yaw, abs_tol=1e-9)
    reposition_probe = AutoNavigationV3.__new__(AutoNavigationV3)
    reposition_probe.nav_cfg = nav
    reposition_probe.waypoints = nav["waypoints"]
    reposition_probe.state = TaskState.BOX_PICK_FULL
    reposition_probe.pending_nav_target = {"x": 1.0, "y": 2.0, "yaw": 0.37}
    reposition_probe.box_interaction_center_base = (0.8, 0.03, -0.5)
    reposition_probe.box_interaction_center_click_id = 1
    computed = reposition_probe._compute_box_lateral_reposition_target()
    assert computed is not None
    reposition_target, lateral_error, move_distance = computed
    assert math.isclose(lateral_error, 0.03, abs_tol=1e-9)
    assert math.isclose(move_distance, 0.03, abs_tol=1e-9)
    forward_axis = (
        math.cos(reposition_probe.pending_nav_target["yaw"]),
        math.sin(reposition_probe.pending_nav_target["yaw"]),
    )
    delta = (
        reposition_target["x"] - reposition_probe.pending_nav_target["x"],
        reposition_target["y"] - reposition_probe.pending_nav_target["y"],
    )
    assert math.isclose(
        delta[0] * forward_axis[0] + delta[1] * forward_axis[1],
        0.0,
        abs_tol=1e-9,
    )
    assert math.isclose(reposition_target["yaw"], 0.37, abs_tol=1e-9)
    reposition_probe.box_interaction_center_base = (0.8, -0.12, -0.5)
    reposition_probe.box_interaction_center_click_id = 2
    computed = reposition_probe._compute_box_lateral_reposition_target()
    assert computed is not None
    _, lateral_error, move_distance = computed
    assert math.isclose(lateral_error, -0.12, abs_tol=1e-9)
    assert math.isclose(move_distance, 0.12, abs_tol=1e-9)
    placement_probe = AutoNavigationV3.__new__(AutoNavigationV3)
    placement_probe.nav_cfg = nav
    placement_probe.waypoints = nav["waypoints"]
    placement_probe.state = TaskState.PLACE_OBJECT_1
    placement_probe.pending_nav_target = {"x": 1.0, "y": 2.0, "yaw": 0.37}
    placement_probe.box_interaction_center_base = None
    placement_probe.box_interaction_center_click_id = None
    placement_probe.box_target_map_position = (
        1.0 - 0.08 * math.sin(0.37),
        2.0 + 0.08 * math.cos(0.37),
        0.0,
    )
    placement_probe.box_target_map_mono = time.monotonic()
    computed = placement_probe._compute_box_lateral_reposition_target()
    assert computed is not None
    _, lateral_error, move_distance = computed
    assert math.isclose(lateral_error, 0.08, abs_tol=1e-9)
    assert math.isclose(move_distance, 0.08, abs_tol=1e-9)
    maximum = int(nav["box_place_max_unreachable"])
    assert maximum >= 1
    print(
        "V3 self-test PASS: "
        f"{len(TaskState)} states, "
        f"{len(NOMINAL_SEQUENCE) - 1} nominal transitions, "
        "双配置合并、固定A/B点导航、五次不可达后箱体中心左右重定位、"
        "重导航后低头重搜箱体、自主放箱信号重试、"
        "单件/双件清箱计数和动态箱外放置检查通过"
    )
    return 0


def main(args: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="THEMIS auto navigation V3")
    parser.add_argument(
        "--self-test", action="store_true",
        help="仅校验配置和状态覆盖，不启动ROS节点")
    parser.add_argument(
        "--settings", default=DEFAULT_SETTINGS_PATH,
        help="Beta/settings.conf路径")
    parser.add_argument(
        "--auto-settings", default=DEFAULT_AUTO_SETTINGS_PATH,
        help="auto_navigation6.conf自主流程配置路径")
    known, ros_args = parser.parse_known_args(args)
    if known.self_test:
        return run_self_test(known.settings, known.auto_settings)

    # 保留ROS参数；两个命令行路径分别覆盖两个ROS参数。
    effective_ros_args = list(ros_args)
    path_parameters = []
    if known.settings != DEFAULT_SETTINGS_PATH:
        path_parameters.extend(["-p", f"settings_path:={known.settings}"])
    if known.auto_settings != DEFAULT_AUTO_SETTINGS_PATH:
        path_parameters.extend([
            "-p", f"auto_settings_path:={known.auto_settings}"])
    if path_parameters:
        effective_ros_args.extend(["--ros-args", *path_parameters])
    rclpy.init(args=effective_ros_args)
    node: Optional[AutoNavigationV3] = None
    try:
        node = AutoNavigationV3()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
