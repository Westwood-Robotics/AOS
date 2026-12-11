"""HDF5 data-access layer for THEMIS log replay.

Phase 1 of the replay-server PRD (``Log/test.md``).

Responsibilities
----------------
* Scan an HDF5 log file and discover every module group together with the
  time-axis dataset that indexes its samples.
* Compute the global time span (``global_start`` / ``global_end``) from all
  modules, independent of any single "primary" module.
* Resolve a relative time (0.0 .. total_duration) into one aligned, full-state
  snapshot by locating each module's sample with ``bisect_left``.

The class is intentionally storage-only: it never depends on FastAPI, on the
replay engine, or on a WebSocket connection.
"""

from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

import h5py
import numpy as np

# Dataset names that carry timing information but are *not* data fields.  The
# logger stores three per-module time axes; ``source_timestamp`` is the raw
# shared-memory timestamp (often all zeros in practice), while
# ``read_timestamp_ns`` / ``cycle_timestamp_ns`` are the monotonic wall-clock
# axes actually useful for replay.
_TIME_AXIS_CANDIDATES: Tuple[str, ...] = (
    "read_timestamp_ns",
    "cycle_timestamp_ns",
    "source_timestamp",
    "timestamp",
)

_NON_DATA_FIELDS = frozenset(
    {
        "timestamp",
        "source_timestamp",
        "read_timestamp_ns",
        "cycle_timestamp_ns",
    }
)

#: Timestamps larger than this are treated as nanoseconds and scaled to
#: seconds for the public (relative-time) API.  Anything smaller (e.g. a
#: plain Unix ``float`` timestamp) is left unchanged.
_NS_THRESHOLD = 1e15
_NS_PER_SECOND = 1e9


@dataclass
class ModuleIndex:
    """Time-axis metadata for one HDF5 module group."""

    name: str
    time_axis: str
    timestamps: np.ndarray
    data_fields: Tuple[str, ...] = field(default_factory=tuple)

    def locate(self, abs_ts: float) -> int:
        """Return the index of the last sample with timestamp ``<= abs_ts``.

        Uses ``bisect_right - 1`` so a request exactly equal to a stored
        timestamp hits that sample.  Out-of-range requests clamp to the
        nearest available sample (first or last).
        """
        if not self.timestamps.size:
            return -1
        index = bisect_right(self.timestamps, abs_ts) - 1
        if index < 0:
            return 0
        if index >= len(self.timestamps):
            return len(self.timestamps) - 1
        return index

    def sample(self, index: int) -> float:
        """Return the actual timestamp of the sample at ``index``."""
        if index < 0:
            return float(self.timestamps[0])
        if index >= len(self.timestamps):
            return float(self.timestamps[-1])
        return float(self.timestamps[index])


class H5Provider:
    """Read-only, index-based access to a single THEMIS HDF5 log file."""

    def __init__(self, file_path: Union[str, Path]) -> None:
        self.file_path = Path(file_path)
        if not self.file_path.is_file():
            raise FileNotFoundError(f"Log file not found: {self.file_path}")

        self._file: h5py.File = h5py.File(self.file_path, "r")
        self._modules: Dict[str, ModuleIndex] = {}
        self._time_scale: float = 1.0
        self._scan()
        self._detect_time_scale()

    # -- discovery ---------------------------------------------------------

    def _scan(self) -> None:
        """Discover module groups and their time axes."""
        for group_name in self._file.keys():
            group = self._file[group_name]
            if not hasattr(group, "keys"):
                continue

            time_axis = self._detect_time_axis(group)
            if time_axis is None:
                # 时间轴全 0/常数（logger 记录的是共享内存里未更新的 timestamp）：
                # 用采样序号兜底，按 10Hz 主频换算成秒，保证回放时长正确。
                ts_dataset = group["timestamp"] if "timestamp" in group else None
                if not isinstance(ts_dataset, h5py.Dataset):
                    continue
                timestamps = np.arange(ts_dataset.shape[0], dtype=np.float64) / 10.0
                time_axis = "timestamp"
            else:
                timestamps = np.asarray(group[time_axis][:])

            if timestamps.size == 0:
                continue

            data_fields = tuple(
                key
                for key in group.keys()
                if key not in _NON_DATA_FIELDS
            )
            self._modules[group_name] = ModuleIndex(
                name=group_name,
                time_axis=time_axis,
                timestamps=timestamps,
                data_fields=data_fields,
            )

        if not self._modules:
            raise ValueError(
                f"No data modules found in {self.file_path}; "
                "the file may be empty or use an unknown schema."
            )

    def _detect_time_scale(self) -> None:
        """Derive the seconds-per-tick factor from the raw time axis."""
        raw_start = min(m.timestamps[0] for m in self._modules.values())
        if abs(raw_start) > _NS_THRESHOLD:
            self._time_scale = _NS_PER_SECOND
        else:
            self._time_scale = 1.0

    @staticmethod
    def _detect_time_axis(group: h5py.Group) -> Optional[str]:
        """Pick the per-module time axis used for replay alignment.

        Preference order: a 1-D numeric dataset named ``read_timestamp_ns``,
        then ``cycle_timestamp_ns``, then ``source_timestamp``, then a plain
        ``timestamp``.  A candidate is rejected when it is constant (the logger
        may write ``source_timestamp`` as all zeros).
        """
        for name in _TIME_AXIS_CANDIDATES:
            if name not in group:
                continue
            dataset = group[name]
            if not isinstance(dataset, h5py.Dataset):
                continue
            values = np.asarray(dataset[:])
            if values.ndim != 1 or values.size < 2:
                continue
            if not np.issubdtype(values.dtype, np.number):
                continue
            if float(values.max()) == float(values.min()):
                continue
            return name
        return None

    # -- global time boundary ---------------------------------------------

    @property
    def global_start_raw(self) -> float:
        """Earliest timestamp across all modules, in raw axis units."""
        return float(min(m.timestamps[0] for m in self._modules.values()))

    @property
    def global_end_raw(self) -> float:
        """Latest timestamp across all modules, in raw axis units."""
        return float(max(m.timestamps[-1] for m in self._modules.values()))

    @property
    def global_start(self) -> float:
        """Earliest timestamp across all modules, in seconds."""
        return self.global_start_raw / self._time_scale

    @property
    def global_end(self) -> float:
        """Latest timestamp across all modules, in seconds."""
        return self.global_end_raw / self._time_scale

    @property
    def total_duration(self) -> float:
        """``global_end - global_start``, in seconds."""
        return self.global_end - self.global_start

    @property
    def record_start_time(self) -> float:
        """Recording start as Unix seconds, including legacy-log fallback."""
        if self.global_start >= 1_000_000_000:
            return self.global_start
        created_at_ns = self._file.attrs.get("created_at_unix_ns")
        return float(created_at_ns) / _NS_PER_SECOND if created_at_ns is not None else 0.0

    @property
    def record_utc_offset_seconds(self) -> int:
        """UTC offset used by the logger when the recording was created."""
        stored_offset = self._file.attrs.get("record_utc_offset_seconds")
        if stored_offset is not None:
            return int(stored_offset)
        local_time = datetime.fromtimestamp(self.record_start_time).astimezone()
        return int(local_time.utcoffset().total_seconds()) if local_time.utcoffset() else 0

    # -- query API ---------------------------------------------------------

    @property
    def modules(self) -> Tuple[str, ...]:
        """Names of all discovered module groups."""
        return tuple(self._modules.keys())

    def module(self, name: str) -> ModuleIndex:
        """Return the :class:`ModuleIndex` for ``name``."""
        if name not in self._modules:
            raise KeyError(f"Unknown module: {name}")
        return self._modules[name]

    def get_snapshot(
        self,
        rel_time: float,
        *,
        include_timestamp: bool = False,
        modules: Optional[List[str]] = None,
    ) -> Dict[str, Any]:
        """Return the full-state snapshot aligned to relative time ``rel_time``.

        ``rel_time`` is interpreted in the same unit as the file's time axis
        (nanoseconds for the current logger).  Each module contributes the last
        sample whose timestamp is ``<= abs_ts``; fields are returned as NumPy
        arrays unless ``as_lists`` is requested.  The module ``timestamp``
        dataset is dropped from the field payload by default.
        """
        rel_time = float(rel_time)
        abs_ts = self.global_start_raw + rel_time * self._time_scale

        selected = (
            [self._modules[name] for name in modules]
            if modules is not None
            else list(self._modules.values())
        )

        snapshot: Dict[str, Any] = {}
        for module in selected:
            group = self._file[module.name]
            index = module.locate(abs_ts)
            if index < 0:
                # Module has no samples at all; nothing to align.
                continue

            row: Dict[str, Any] = {}
            if include_timestamp:
                row["timestamp"] = module.sample(index)
            for field_name in module.data_fields:
                row[field_name] = group[field_name][index]
            snapshot[module.name] = row

        return snapshot

    # -- lifecycle ---------------------------------------------------------

    def close(self) -> None:
        """Release the HDF5 file handle."""
        if self._file is not None:
            try:
                self._file.close()
            finally:
                self._file = None

    @property
    def is_open(self) -> bool:
        return self._file is not None

    def __enter__(self) -> "H5Provider":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        return (
            f"H5Provider(file={self.file_path.name}, "
            f"modules={len(self._modules)}, "
            f"duration={self.total_duration})"
        )
