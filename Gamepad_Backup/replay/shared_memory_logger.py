#!/usr/bin/env python3
"""Read selected THEMIS shared-memory data and store it in compressed HDF5."""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import shutil
import signal
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, MutableMapping, Optional, Sequence

import numpy as np


SCHEMA_VERSION = "1.3.0"
HIGH_RATE_HZ = 10
MEDIUM_RATE_HZ = 5
LOW_RATE_HZ = 1
MEDIUM_RATE_DIVISOR = HIGH_RATE_HZ // MEDIUM_RATE_HZ
LOW_RATE_DIVISOR = HIGH_RATE_HZ // LOW_RATE_HZ
DATE_DIRECTORY_PATTERN = re.compile(r"^\d{4}-\d{2}-\d{2}$")


def _flush_and_sync_h5_file(h5_file: Any) -> None:
    """Flush HDF5 buffers and sync the underlying file descriptor.

    This is intentionally used only when a file is being closed or repaired;
    it is not part of the per-batch recording path.
    """
    h5_file.flush()
    file_handle = h5_file.id.get_vfd_handle()
    if isinstance(file_handle, tuple):
        file_handle = file_handle[0]
    os.fsync(int(file_handle))


def _joint_state_fields() -> tuple[str, ...]:
    return ("joint_positions", "joint_velocities", "joint_torques")


def _foot_fields(side: str) -> tuple[str, ...]:
    prefix = f"{side}_foot"
    return (
        f"{prefix}_rotation_matrix",
        f"{prefix}_angular_rate",
        f"{prefix}_position",
        f"{prefix}_velocity",
        f"{prefix}_contact_state",
        f"{prefix}_contact_force",
    )


def _hand_fields(side: str) -> tuple[str, ...]:
    prefix = f"{side}_hand"
    return (
        f"{prefix}_rotation_matrix",
        f"{prefix}_angular_rate",
        f"{prefix}_position",
        f"{prefix}_velocity",
        f"{prefix}_payload_mass",
        f"{prefix}_payload_torque",
        f"{prefix}_load_valid",
        f"{prefix}_wrench",
        f"{prefix}_wrench_valid",
        f"{prefix}_contact_state",
    )


def _actuator_state_fields(prefix: str) -> tuple[str, ...]:
    return (
        f"{prefix}_positions",
        f"{prefix}_velocities",
        f"{prefix}_currents",
        f"{prefix}_temperatures",
        f"{prefix}_voltages",
        f"{prefix}_errors",
    )


def _joint_command_fields(prefix: str) -> tuple[str, ...]:
    return (
        "goal_joint_positions",
        "goal_joint_velocities",
        "goal_joint_torques",
        f"{prefix}_enable_statuses",
        f"{prefix}_operating_modes",
        f"{prefix}_proportional_gains",
        f"{prefix}_derivative_gains",
    )

THREAD_FIELDS = (
    "bear_right_leg",
    "bear_left_leg",
    "bear_right_arm",
    "bear_left_arm",
    "bear_head",
    "dxl_right_hand",
    "dxl_left_hand",
    "sense",
    "estimation",
    "control",
    "locomotion_manager",
    "locomotion_planner",
    "manipulation",
    "command",
    "battery",
)


HIGH_RATE_FIELDS: Dict[str, tuple[str, ...]] = {
    "SENSE_STATE": (
        "imu_acceleration",
        "imu_angular_rate",
        "imu_euler_angles",
        "imu_rotation_matrix",
    ),
    "RIGHT_LEG_JOINT_STATE": _joint_state_fields(),
    "LEFT_LEG_JOINT_STATE": _joint_state_fields(),
    "RIGHT_ARM_JOINT_STATE": _joint_state_fields(),
    "LEFT_ARM_JOINT_STATE": _joint_state_fields(),
    "HEAD_JOINT_STATE": _joint_state_fields(),
    "RIGHT_HAND_JOINT_STATE": _joint_state_fields(),
    "LEFT_HAND_JOINT_STATE": _joint_state_fields(),
    "RIGHT_LEG_BEAR_STATE": _actuator_state_fields("bear"),
    "LEFT_LEG_BEAR_STATE": _actuator_state_fields("bear"),
    "RIGHT_ARM_BEAR_STATE": _actuator_state_fields("bear"),
    "LEFT_ARM_BEAR_STATE": _actuator_state_fields("bear"),
    "HEAD_BEAR_STATE": _actuator_state_fields("bear"),
    "RIGHT_HAND_DXL_STATE": _actuator_state_fields("dxl"),
    "LEFT_HAND_DXL_STATE": _actuator_state_fields("dxl"),
    "RIGHT_LEG_JOINT_COMMAND": _joint_command_fields("bear"),
    "LEFT_LEG_JOINT_COMMAND": _joint_command_fields("bear"),
    "RIGHT_ARM_JOINT_COMMAND": _joint_command_fields("bear"),
    "LEFT_ARM_JOINT_COMMAND": _joint_command_fields("bear"),
    "HEAD_JOINT_COMMAND": _joint_command_fields("bear"),
    "RIGHT_HAND_JOINT_COMMAND": _joint_command_fields("dxl"),
    "LEFT_HAND_JOINT_COMMAND": _joint_command_fields("dxl"),
    "BASE_STATE": (
        "base_position",
        "base_velocity",
        "base_acceleration",
        "base_rotation_matrix",
        "base_angular_rate",
    ),
    "COM_STATE": (
        "com_position",
        "com_velocity",
    ),
    "LOCOMOTION_REFERENCE": (
        "locomotion_mode",
        "locomotion_phase",
        "base_rotation_matrix",
        "base_angular_rate",
        "com_position",
        "com_velocity",
        "com_acceleration",
    ),
    "MANIPULATION_REFERENCE": (
        "right_manipulation_mode",
        "right_manipulation_phase",
        "left_manipulation_mode",
        "left_manipulation_phase",
    ),
    "MANIPULATION_COMMAND": (
        "com_position_change",
        "base_euler_angle_change",
        "enable_command",
    ),
}


MEDIUM_RATE_FIELDS: Dict[str, tuple[str, ...]] = {
    "GAMEPAD_STATE": (
        "U", "D", "L", "R", "A", "B", "X", "Y",
        "LZ", "LS", "LS2", "LSP", "LSM",
        "RZ", "RS", "RS2", "RSP", "RSM",
        "ST", "BK", "ALT", "FN",
        "LX", "LY", "RX", "RY", "LSZ", "RSZ",
        "STAND", "WALK", "NAVIGATION", "MANIPULATION", "APF",
        "UPDATE", "connection",
    ),
    "USER_COMMAND": (
        "locomotion_mode",
        "walking_mode",
        "horizontal_position",
        "horizontal_velocity",
        "base_yaw",
        "base_yaw_rate",
        "com_position_change",
        "base_euler_angle_change",
        "right_foot_yaw_change",
        "left_foot_yaw_change",
        "cop_clearance_change",
    ),
}


LOW_RATE_FIELDS: Dict[str, tuple[str, ...]] = {
    "THREAD_STATE": (
        "bear_right_leg",
        "bear_left_leg",
        "bear_right_arm",
        "bear_left_arm",
        "bear_head",
        "dxl_right_hand",
        "dxl_left_hand",
        "sense",
        "estimation",
        "control",
        "locomotion_manager",
        "locomotion_planner",
        "manipulation",
        "command",
        "battery",
    ),
    "BATTERY_STATE": (
        "battery_statuses",
        "error_statuses",
        "battery_voltages",
        "cell_voltages",
        "present_currents",
        "temperatures",
    ),
}


UINT8_FIELDS = {
    "foot_contact_state",
    "right_foot_contact_state",
    "left_foot_contact_state",
    "right_hand_load_valid",
    "left_hand_load_valid",
    "right_hand_wrench_valid",
    "left_hand_wrench_valid",
    "right_hand_contact_state",
    "left_hand_contact_state",
    "dsg_statuses",
    "chg_statuses",
    "bear_enable_statuses",
    "dxl_enable_statuses",
    "idle",
    "contacted",
    "force_reached",
    "lost",
    "start",
    "grasp_zero",
    "grasp_ready",
    "grasp_open",
}

INT32_FIELDS = {
    "battery_statuses",
    "error_statuses",
    "bear_errors",
    "dxl_errors",
    "bear_operating_modes",
    "dxl_operating_modes",
    "locomotion_mode",
    "locomotion_phase",
    "right_foot_phase",
    "left_foot_phase",
    "right_manipulation_mode",
    "right_manipulation_phase",
    "right_hand_phase",
    "left_manipulation_mode",
    "left_manipulation_phase",
    "left_hand_phase",
    "posture",
    "grip",
    "Ns",
    "side",
}


def storage_dtype(module_name: str, field_name: str) -> np.dtype:
    """Return the stable on-disk dtype for a selected field."""
    if module_name in {"THREAD_STATE", "THREAD_COMMAND"}:
        return np.dtype(np.int8)
    if field_name in UINT8_FIELDS:
        return np.dtype(np.uint8)
    if field_name in INT32_FIELDS:
        return np.dtype(np.int32)
    return np.dtype(np.float64)


def schema_metadata() -> Dict[str, Any]:
    return {
        "schema_version": SCHEMA_VERSION,
        "high_rate_hz": HIGH_RATE_HZ,
        "medium_rate_hz": MEDIUM_RATE_HZ,
        "low_rate_hz": LOW_RATE_HZ,
        "high_rate_fields": HIGH_RATE_FIELDS,
        "medium_rate_fields": MEDIUM_RATE_FIELDS,
        "low_rate_fields": LOW_RATE_FIELDS,
    }


@dataclass
class ModuleSample:
    timestamp: float
    values: Dict[str, np.ndarray]


@dataclass
class CycleSample:
    cycle_index: int
    cycle_timestamp_ns: int
    modules: Dict[str, ModuleSample]


class SharedMemorySampler:
    """Read and copy the configured fields from shared-memory managers."""

    def __init__(
        self,
        memory_module: Any,
        high_rate_fields: Mapping[str, Sequence[str]] = HIGH_RATE_FIELDS,
        medium_rate_fields: Mapping[str, Sequence[str]] = MEDIUM_RATE_FIELDS,
        low_rate_fields: Mapping[str, Sequence[str]] = LOW_RATE_FIELDS,
    ) -> None:
        self.memory_module = memory_module
        self.high_rate_fields = high_rate_fields
        self.medium_rate_fields = medium_rate_fields
        self.low_rate_fields = low_rate_fields
        self.read_errors: MutableMapping[str, int] = {}

    def sample_cycle(self, cycle_index: int) -> CycleSample:
        cycle_timestamp_ns = time.time_ns()
        modules: Dict[str, ModuleSample] = {}
        self._sample_group(self.high_rate_fields, modules)
        if cycle_index % MEDIUM_RATE_DIVISOR == 0:
            self._sample_group(self.medium_rate_fields, modules)
        if cycle_index % LOW_RATE_DIVISOR == 0:
            self._sample_group(self.low_rate_fields, modules)
        return CycleSample(cycle_index, cycle_timestamp_ns, modules)

    def _sample_group(
        self,
        field_map: Mapping[str, Sequence[str]],
        destination: Dict[str, ModuleSample],
    ) -> None:
        for module_name, fields in field_map.items():
            try:
                manager = getattr(self.memory_module, module_name)
                raw_data = manager.get()
                timestamp = float(np.asarray(raw_data["timestamp"]).reshape(-1)[0])
                values = {
                    field_name: np.asarray(
                        raw_data[field_name],
                        dtype=storage_dtype(module_name, field_name),
                    ).copy()
                    for field_name in fields
                }
                destination[module_name] = ModuleSample(
                    timestamp=timestamp,
                    values=values,
                )
            except Exception as exc:
                count = self.read_errors.get(module_name, 0) + 1
                self.read_errors[module_name] = count
                if count == 1 or count % 100 == 0:
                    print(
                        f"[LOGGER] Failed to read {module_name} "
                        f"({count} errors): {exc}",
                        file=sys.stderr,
                    )


class BoundedCycleQueue:
    """Bounded queue that discards the oldest cycle when full."""

    def __init__(self, maxsize: int) -> None:
        if maxsize <= 0:
            raise ValueError("queue maxsize must be positive")
        self.queue: queue.Queue[Any] = queue.Queue(maxsize=maxsize)
        self.dropped_cycles = 0
        self._lock = threading.Lock()

    def put_latest(self, item: CycleSample) -> None:
        try:
            self.queue.put_nowait(item)
            return
        except queue.Full:
            pass

        try:
            self.queue.get_nowait()
        except queue.Empty:
            pass
        else:
            with self._lock:
                self.dropped_cycles += 1

        self.queue.put_nowait(item)

    def get_dropped_cycles(self) -> int:
        with self._lock:
            return self.dropped_cycles


class H5LogFile:
    """One active HDF5 file with append-only datasets."""

    def __init__(self, h5py_module: Any, output_root: Path, log_date: str) -> None:
        self.h5py = h5py_module
        self.output_root = output_root
        self.log_date = log_date
        date_directory = output_root / log_date
        date_directory.mkdir(parents=True, exist_ok=True)

        now = datetime.now().astimezone()
        stem = f"themis_{now:%Y-%m-%d_%H-%M-%S-%f}_{os.getpid()}"
        self.partial_path = date_directory / f"{stem}.partial.h5"
        self.final_path = date_directory / f"{stem}.h5"
        self.file = self.h5py.File(self.partial_path, "w")
        self.file.attrs["schema_version"] = SCHEMA_VERSION
        self.file.attrs["created_at_unix_ns"] = np.int64(time.time_ns())
        self.file.attrs["created_at_local"] = now.isoformat()
        self.file.attrs["record_timezone_name"] = now.tzname() or str(now.tzinfo)
        self.file.attrs["record_utc_offset_seconds"] = np.int32(
            now.utcoffset().total_seconds() if now.utcoffset() is not None else 0
        )
        self.file.attrs["high_rate_hz"] = HIGH_RATE_HZ
        self.file.attrs["medium_rate_hz"] = MEDIUM_RATE_HZ
        self.file.attrs["low_rate_hz"] = LOW_RATE_HZ
        self.file.attrs["schema_json"] = json.dumps(schema_metadata(), sort_keys=True)
        self.file.attrs["dropped_cycles"] = np.int64(0)

    def append_cycles(self, cycles: Sequence[CycleSample], dropped_cycles: int) -> None:
        by_module: Dict[str, list[ModuleSample]] = {}
        for cycle in cycles:
            for module_name, sample in cycle.modules.items():
                by_module.setdefault(module_name, []).append(sample)

        for module_name, samples in by_module.items():
            group = self.file.require_group(module_name)
            self._append_dataset(
                group,
                "cycle_timestamp_ns",
                np.asarray(
                    [
                        cycle.cycle_timestamp_ns
                        for cycle in cycles
                        if module_name in cycle.modules
                    ],
                    dtype=np.int64,
                ),
            )
            self._append_dataset(
                group,
                "timestamp",
                np.asarray([sample.timestamp for sample in samples], dtype=np.float64),
            )

            field_names = samples[0].values.keys()
            for field_name in field_names:
                values = np.stack([sample.values[field_name] for sample in samples])
                dataset = self._append_dataset(group, field_name, values)
                if "unit" not in dataset.attrs:
                    dataset.attrs["unit"] = "unspecified"

        self.file.attrs.modify("dropped_cycles", np.int64(dropped_cycles))
        self.file.flush()

    def _append_dataset(self, group: Any, name: str, values: np.ndarray) -> Any:
        if name not in group:
            shape = (0,) + values.shape[1:]
            maxshape = (None,) + values.shape[1:]
            chunk_rows = max(1, min(128, values.shape[0] * 4))
            chunks = (chunk_rows,) + values.shape[1:]
            dataset = group.create_dataset(
                name,
                shape=shape,
                maxshape=maxshape,
                chunks=chunks,
                dtype=values.dtype,
                compression="gzip",
                compression_opts=3,
                shuffle=True,
            )
        else:
            dataset = group[name]
            if dataset.shape[1:] != values.shape[1:]:
                raise ValueError(
                    f"Shape changed for {group.name}/{name}: "
                    f"{dataset.shape[1:]} -> {values.shape[1:]}"
                )
            if dataset.dtype != values.dtype:
                raise ValueError(
                    f"Dtype changed for {group.name}/{name}: "
                    f"{dataset.dtype} -> {values.dtype}"
                )

        old_size = dataset.shape[0]
        dataset.resize(old_size + values.shape[0], axis=0)
        dataset[old_size:] = values
        return dataset

    def close(self, finalize: bool) -> Path:
        if self.file:
            # Sync the completed file once, during shutdown/rotation, before
            # exposing it as a replayable log.
            _flush_and_sync_h5_file(self.file)
            self.file.close()
            self.file = None
        if finalize:
            os.replace(self.partial_path, self.final_path)
            return self.final_path
        return self.partial_path


def log_date_from_unix_ns(timestamp_ns: int) -> str:
    return datetime.fromtimestamp(timestamp_ns / 1_000_000_000).strftime("%Y-%m-%d")


def _pid_from_log_filename(filename: str) -> Optional[int]:
    """Extract the PID from ``themis_..._<pid>.partial.h5``."""
    stem = filename
    if stem.endswith(".partial.h5"):
        stem = stem[: -len(".partial.h5")]
    elif stem.endswith(".h5"):
        stem = stem[: -len(".h5")]
    parts = stem.split("_")
    if parts and parts[-1].isdigit():
        return int(parts[-1])
    return None


def _pid_alive(pid: int) -> bool:
    """Return whether a process with ``pid`` is currently alive (never kills)."""
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True  # 进程存在但无权限，视为活着
    return True


def _repair_partial_h5(h5py_module: Any, file_path: Path) -> bool:
    """Check a stale append-only HDF5 file and trim incomplete final chunks.

    The logger appends rows to chunked datasets.  If power is lost while the
    final compressed chunk is being written, reading that chunk fails.  The
    preceding chunks remain valid, so trim the affected module to the first
    bad chunk and keep all datasets in that module row-aligned.
    """
    repaired = False
    try:
        with h5py_module.File(file_path, "r+") as h5_file:
            group_paths: list[str] = []

            def collect_groups(name: str, obj: Any) -> None:
                if isinstance(obj, h5py_module.Group):
                    group_paths.append(name)

            h5_file.visititems(collect_groups)

            for group_path in group_paths:
                group = h5_file[group_path]
                datasets = [
                    obj
                    for obj in group.values()
                    if isinstance(obj, h5py_module.Dataset)
                ]
                if not datasets:
                    continue

                safe_rows = min(
                    (dataset.shape[0] for dataset in datasets if dataset.ndim > 0),
                    default=0,
                )
                for dataset in datasets:
                    if dataset.ndim == 0 or dataset.shape[0] == 0:
                        if dataset.ndim == 0:
                            dataset[()]
                        continue
                    if dataset.chunks is None:
                        try:
                            dataset[:]
                        except Exception as exc:
                            raise OSError(
                                f"Cannot safely repair contiguous dataset "
                                f"{dataset.name}"
                            ) from exc
                        continue

                    chunk_rows = dataset.chunks[0]
                    last_chunk_start = (
                        (dataset.shape[0] - 1) // chunk_rows
                    ) * chunk_rows
                    try:
                        dataset[last_chunk_start : dataset.shape[0]]
                    except Exception:
                        # The logger only appends, so an interrupted write can
                        # only leave the final chunk incomplete.
                        safe_rows = min(safe_rows, last_chunk_start)

                for dataset in datasets:
                    if dataset.ndim == 0 or dataset.shape[0] <= safe_rows:
                        continue
                    print(
                        f"[LOGGER] Truncating {dataset.name}: "
                        f"{dataset.shape[0]} -> {safe_rows} rows"
                    )
                    dataset.resize(safe_rows, axis=0)
                    repaired = True

            _flush_and_sync_h5_file(h5_file)
    except OSError:
        raise
    except Exception as exc:
        raise OSError(f"Cannot repair HDF5 file {file_path}") from exc
    return repaired


def prune_old_log_dates(output_root: Path, keep_dates: int) -> list[Path]:
    """Remove date directories older than the newest ``keep_dates`` entries."""
    if keep_dates <= 0:
        raise ValueError("keep_dates must be positive")
    if not output_root.exists():
        return []

    date_directories = sorted(
        path
        for path in output_root.iterdir()
        if path.is_dir() and DATE_DIRECTORY_PATTERN.fullmatch(path.name)
    )
    old_directories = date_directories[:-keep_dates]
    output_root_resolved = output_root.resolve()
    removed: list[Path] = []
    for directory in old_directories:
        resolved = directory.resolve()
        if resolved.parent != output_root_resolved:
            raise RuntimeError(f"Refusing to remove unexpected path: {resolved}")
        shutil.rmtree(resolved)
        removed.append(directory)
    return removed


class H5FileManager:
    """Rotate HDF5 files at local midnight and enforce date retention."""

    def __init__(
        self,
        h5py_module: Any,
        output_root: Path,
        keep_dates: int,
        min_free_gib: float,
    ) -> None:
        self.h5py = h5py_module
        self.output_root = output_root
        self.keep_dates = keep_dates
        self.min_free_bytes = int(min_free_gib * 1024**3)
        self.current: Optional[H5LogFile] = None
        self.output_root.mkdir(parents=True, exist_ok=True)
        self._recover_stale_partials()
        prune_old_log_dates(self.output_root, self.keep_dates)

    def _recover_stale_partials(self) -> None:
        """Check and recover leftover ``.partial.h5`` files.

        强杀/断电时 logger 来不及把 partial 改名为正式文件。下次启动时，
        扫描所有日期目录下的 ``*.partial.h5``，若其 PID 已死则检查并转正；
        PID 仍在存活的（正在写入）则跳过，绝不强杀或动它。
        """
        if not self.output_root.exists():
            return
        for date_directory in self.output_root.iterdir():
            if not (date_directory.is_dir()
                    and DATE_DIRECTORY_PATTERN.fullmatch(date_directory.name)):
                continue
            for partial in date_directory.glob("*.partial.h5"):
                pid = _pid_from_log_filename(partial.name)
                if pid is not None and _pid_alive(pid):
                    continue  # 仍有进程在写，只扫描不动它
                final = partial.with_name(partial.name[: -len(".partial.h5")] + ".h5")
                try:
                    repaired = _repair_partial_h5(self.h5py, partial)
                    os.replace(partial, final)
                    action = "Repaired and recovered" if repaired else "Checked and recovered"
                    print(f"[LOGGER] {action} stale partial -> {final}")
                except OSError as exc:
                    print(
                        f"[LOGGER] Failed to check/recover {partial}: {exc}",
                        file=sys.stderr,
                    )

    def append_cycles(self, cycles: Sequence[CycleSample], dropped_cycles: int) -> None:
        if not cycles:
            return
        grouped: Dict[str, list[CycleSample]] = {}
        for cycle in cycles:
            log_date = log_date_from_unix_ns(cycle.cycle_timestamp_ns)
            grouped.setdefault(log_date, []).append(cycle)

        for log_date, date_cycles in grouped.items():
            if self.current is None or self.current.log_date != log_date:
                self._rotate(log_date)
            self._check_disk_space()
            assert self.current is not None
            self.current.append_cycles(date_cycles, dropped_cycles)

    def _rotate(self, log_date: str) -> None:
        if self.current is not None:
            closed_path = self.current.close(finalize=True)
            print(f"[LOGGER] Closed {closed_path}")
        self.current = H5LogFile(self.h5py, self.output_root, log_date)
        print(f"[LOGGER] Recording {self.current.partial_path}")
        removed = prune_old_log_dates(self.output_root, self.keep_dates)
        for path in removed:
            print(f"[LOGGER] Removed old log date {path}")

    def _check_disk_space(self) -> None:
        free_bytes = shutil.disk_usage(self.output_root).free
        if free_bytes < self.min_free_bytes:
            raise RuntimeError(
                f"Disk free space is below the configured limit: "
                f"{free_bytes / 1024**3:.2f} GiB available, "
                f"{self.min_free_bytes / 1024**3:.2f} GiB required"
            )

    def close(self, finalize: bool) -> Optional[Path]:
        if self.current is None:
            return None
        path = self.current.close(finalize=finalize)
        self.current = None
        return path


STOP_WRITER = object()


class H5WriterThread(threading.Thread):
    def __init__(
        self,
        cycle_queue: BoundedCycleQueue,
        file_manager: H5FileManager,
        batch_seconds: float,
    ) -> None:
        super().__init__(name="themis-h5-writer", daemon=False)
        self.cycle_queue = cycle_queue
        self.file_manager = file_manager
        self.batch_seconds = batch_seconds
        self.error: Optional[BaseException] = None

    def run(self) -> None:
        batch: list[CycleSample] = []
        deadline = time.monotonic() + self.batch_seconds
        finalize = False
        try:
            while True:
                timeout = max(0.0, deadline - time.monotonic())
                try:
                    item = self.cycle_queue.queue.get(timeout=timeout)
                except queue.Empty:
                    item = None

                if item is STOP_WRITER:
                    if batch:
                        self._write(batch)
                    finalize = True
                    break
                if item is not None:
                    batch.append(item)

                if batch and time.monotonic() >= deadline:
                    self._write(batch)
                    batch = []
                    deadline = time.monotonic() + self.batch_seconds
                elif item is None:
                    deadline = time.monotonic() + self.batch_seconds
        except BaseException as exc:
            self.error = exc
            print(f"[LOGGER] Writer failed: {exc}", file=sys.stderr)
        finally:
            try:
                path = self.file_manager.close(finalize=finalize and self.error is None)
                if path is not None:
                    print(f"[LOGGER] Closed {path}")
            except BaseException as exc:
                if self.error is None:
                    self.error = exc
                print(f"[LOGGER] Failed to close HDF5 file: {exc}", file=sys.stderr)

    def _write(self, batch: Sequence[CycleSample]) -> None:
        self.file_manager.append_cycles(
            batch,
            dropped_cycles=self.cycle_queue.get_dropped_cycles(),
        )


class SharedMemoryLogger:
    def __init__(
        self,
        sampler: SharedMemorySampler,
        writer: H5WriterThread,
        cycle_queue: BoundedCycleQueue,
    ) -> None:
        self.sampler = sampler
        self.writer = writer
        self.cycle_queue = cycle_queue
        self.stop_event = threading.Event()
        self.missed_deadlines = 0

    def request_stop(self, signum: Optional[int] = None, _frame: Any = None) -> None:
        if signum is not None:
            print(f"[LOGGER] Received signal {signum}; stopping cleanly")
        self.stop_event.set()

    def run(self) -> None:
        self.writer.start()
        cycle_index = 0
        interval_ns = int(1_000_000_000 / HIGH_RATE_HZ)
        next_deadline_ns = time.monotonic_ns()

        try:
            while not self.stop_event.is_set():
                if self.writer.error is not None:
                    raise RuntimeError("HDF5 writer stopped") from self.writer.error

                now_ns = time.monotonic_ns()
                wait_ns = next_deadline_ns - now_ns
                if wait_ns > 0:
                    self.stop_event.wait(wait_ns / 1_000_000_000)
                    if self.stop_event.is_set():
                        break

                sample = self.sampler.sample_cycle(cycle_index)
                self.cycle_queue.put_latest(sample)
                cycle_index += 1
                next_deadline_ns += interval_ns

                now_ns = time.monotonic_ns()
                if now_ns >= next_deadline_ns + interval_ns:
                    skipped = (now_ns - next_deadline_ns) // interval_ns
                    self.missed_deadlines += int(skipped)
                    next_deadline_ns += int(skipped) * interval_ns
        finally:
            self.stop_event.set()
            if self.writer.is_alive():
                self.cycle_queue.queue.put(STOP_WRITER)
                self.writer.join()
            if self.writer.error is not None:
                raise RuntimeError("Logger stopped because HDF5 writing failed") from self.writer.error


def load_h5py() -> Any:
    try:
        import h5py  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "The shared-memory logger requires h5py. Install the dependency "
            "for the Python environment that runs this script."
        ) from exc
    return h5py


def load_shared_memory_module() -> Any:
    try:
        import Startup.memory_manager as memory_manager
    except Exception as exc:
        raise RuntimeError(
            "Could not connect to Startup.memory_manager. Start/create the "
            "shared-memory segments before running the logger."
        ) from exc
    return memory_manager


def default_output_directory() -> Path:
    return Path("/home/themis/THEMIS/themis-logs")


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=default_output_directory(),
        help="Root directory for date-organized HDF5 logs",
    )
    parser.add_argument("--queue-size", type=int, default=900)
    parser.add_argument("--batch-seconds", type=float, default=1.0)
    parser.add_argument("--keep-dates", type=int, default=4)
    parser.add_argument("--min-free-gib", type=float, default=10.0)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_argument_parser().parse_args(argv)
    if args.batch_seconds <= 0:
        raise ValueError("--batch-seconds must be positive")
    if args.min_free_gib < 0:
        raise ValueError("--min-free-gib cannot be negative")

    h5py = load_h5py()
    memory_manager = load_shared_memory_module()
    cycle_queue = BoundedCycleQueue(args.queue_size)
    sampler = SharedMemorySampler(memory_manager)
    file_manager = H5FileManager(
        h5py_module=h5py,
        output_root=args.output_dir,
        keep_dates=args.keep_dates,
        min_free_gib=args.min_free_gib,
    )
    writer = H5WriterThread(cycle_queue, file_manager, args.batch_seconds)
    logger = SharedMemoryLogger(sampler, writer, cycle_queue)

    for signal_name in ("SIGINT", "SIGTERM", "SIGHUP"):
        if hasattr(signal, signal_name):
            signal.signal(getattr(signal, signal_name), logger.request_stop)

    print(f"[LOGGER] Output root: {args.output_dir}")
    print(
        f"[LOGGER] Sampling at {HIGH_RATE_HZ} Hz / "
        f"{MEDIUM_RATE_HZ} Hz / {LOW_RATE_HZ} Hz"
    )
    try:
        logger.run()
    except KeyboardInterrupt:
        logger.request_stop()
    print(
        f"[LOGGER] Stopped; dropped={cycle_queue.get_dropped_cycles()}, "
        f"missed_deadlines={logger.missed_deadlines}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
