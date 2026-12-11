"""WebSocket replay server for THEMIS HDF5 logs.

Phase 3 of the replay-server PRD (``Log/test.md``).

Layers
------
* Data layer  : :class:`h5_provider.H5Provider`
* Engine layer: :class:`replay_engine.ReplayEngine`
* Comm layer  : this module (FastAPI WebSocket endpoint ``/ws/replay``)

Run::

    python server.py /path/to/logs/date/themis_....h5

Each WebSocket connection gets its own replay session (engine + file handle),
so multiple clients can replay independently.
"""

from __future__ import annotations

import asyncio
import argparse
import re
from pathlib import Path
from typing import Any, Dict, Union

import orjson
import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect

from h5_provider import H5Provider
from replay_engine import ReplayEngine

#: Pusher cadence (~33 FPS), matching the PRD's ``asyncio.sleep(0.03)``.
TICK_SECONDS = 0.03

FilePath = Union[str, Path]


def to_jsonable(value: Any) -> Any:
    """Recursively convert NumPy types to native Python JSON types.

    ``provider.get_snapshot()`` returns ``np.ndarray`` / ``np.generic`` values;
    this makes them safe for ``websocket.send_json`` / ``json.dumps``.
    """
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {key: to_jsonable(val) for key, val in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_jsonable(val) for val in value]
    return value


class ReplaySession:
    """Provider + engine bound to one WebSocket connection."""

    def __init__(self, file_path: FilePath) -> None:
        self.provider = H5Provider(file_path)
        self.engine = ReplayEngine(self.provider.total_duration)

    def handle_command(self, command: Dict[str, Any]) -> None:
        """Apply a single UI command packet."""
        cmd = command.get("cmd")
        if cmd == "play":
            self.engine.play()
        elif cmd == "pause":
            self.engine.pause()
        elif cmd == "speed":
            self.engine.speed = command.get("value", 1.0)
        elif cmd == "seek":
            self.engine.seek(command.get("value", 0.0))
        # Unknown or malformed commands are ignored.

    def select_file(self, file_path: FilePath) -> None:
        """Switch this connection to another log without changing play state."""
        provider = H5Provider(file_path)
        engine = ReplayEngine(provider.total_duration)
        engine.speed = self.engine.speed
        if self.engine.is_playing:
            engine.play()
        self.provider.close()
        self.provider = provider
        self.engine = engine

    def snapshot_payload(self) -> Dict[str, Any]:
        """Build one push frame from the current engine clock."""
        snapshot = self.provider.get_snapshot(self.engine.current_time)
        return {
            "type": "data",
            "progress": self.engine.progress,
            "rel_time": self.engine.current_time,
            "total_duration": self.engine.total_duration,
            "record_start_time": self.provider.record_start_time,
            "record_utc_offset_seconds": self.provider.record_utc_offset_seconds,
            "record_file": self.provider.file_path.name,
            "data": snapshot,
        }

    def close(self) -> None:
        self.provider.close()


class ReplayApp:
    """FastAPI application exposing ``/ws/replay``."""

    def __init__(self, file_path: FilePath) -> None:
        self.file_path = Path(file_path)
        if not self.file_path.exists():
            raise FileNotFoundError(f"Log path not found: {self.file_path}")
        self.log_root = self.file_path.parent.parent
        self.app = FastAPI(title="THEMIS Log Replay Server")
        self._register_routes()

    def _register_routes(self) -> None:
        app = self.app

        @app.get("/")
        async def root() -> Dict[str, Any]:
            return {
                "service": "themis-replay",
                "file": self.file_path.name,
                "ws_endpoint": "/log-replay",
            }

        @app.websocket("/log-replay")
        async def ws_replay(websocket: WebSocket) -> None:
            await websocket.accept()
            session = ReplaySession(self.file_path)
            listen = asyncio.create_task(self._listen_loop(websocket, session))
            push = asyncio.create_task(self._push_loop(websocket, session))

            try:
                done, pending = await asyncio.wait(
                    {listen, push},
                    return_when=asyncio.FIRST_COMPLETED,
                )
            finally:
                for task in (listen, push):
                    if not task.done():
                        task.cancel()
                for task in (listen, push):
                    try:
                        await task
                    except (asyncio.CancelledError, Exception):
                        pass
                session.close()

    async def _listen_loop(
        self,
        websocket: WebSocket,
        session: ReplaySession,
    ) -> None:
        """Task A: receive UI command packets."""
        while True:
            command = await websocket.receive_json()
            if command.get("cmd") == "list_log_dirs":
                await websocket.send_bytes(orjson.dumps({
                    "type": "log_dirs",
                    "data": list_log_dates(self.log_root),
                }))
                continue
            if command.get("cmd") == "list_log_files":
                date_name = str(command.get("value", ""))
                await websocket.send_bytes(orjson.dumps({
                    "type": "log_files",
                    "date": date_name,
                    "data": list_log_files(self.log_root, date_name),
                }))
                continue
            if command.get("cmd") == "select_log_file":
                value = command.get("value")
                try:
                    if not isinstance(value, dict):
                        raise ValueError("date and file are required")
                    session.select_file(resolve_log_file(
                        self.log_root,
                        str(value.get("date", "")),
                        str(value.get("file", "")),
                    ))
                except (FileNotFoundError, OSError, ValueError) as error:
                    await websocket.send_bytes(orjson.dumps({
                        "type": "error",
                        "command": "select_log_file",
                        "message": str(error),
                    }))
                continue
            session.handle_command(command)

    async def _push_loop(
        self,
        websocket: WebSocket,
        session: ReplaySession,
    ) -> None:
        """Task B: push snapshots at ~33 FPS."""
        while True:
            start_time = asyncio.get_event_loop().time() # 记录开始时间

            session.engine.update(TICK_SECONDS)
            payload = session.snapshot_payload()

            binary_data = orjson.dumps(
                payload,
                option=orjson.OPT_SERIALIZE_NUMPY | orjson.OPT_PASSTHROUGH_DATETIME
            )

            # 使用二进制方式发送（比文本方式更快）
            await websocket.send_bytes(binary_data)

            # --- 动态计算等待时间，确保频率稳定 ---
            elapsed = asyncio.get_event_loop().time() - start_time
            await asyncio.sleep(max(0, TICK_SECONDS - elapsed))

def create_app(file_path: FilePath) -> FastAPI:
    """Factory returning the ASGI app (usable with ``uvicorn ... --factory``)."""
    return ReplayApp(file_path).app


#: 默认日志根目录（与 shared_memory_logger 的输出目录一致）。
DEFAULT_LOG_ROOT = Path("/home/themis/THEMIS/themis-logs")
#: 日期目录命名，如 2026-08-19。
_DATE_DIR_PATTERN = re.compile(r"^\d{4}-\d{2}-\d{2}$")


def list_log_dates(log_root: Path = DEFAULT_LOG_ROOT) -> list[str]:
    """扫描日志根目录下所有日期目录（YYYY-MM-DD），返回按时间排序的列表。"""
    if not log_root.is_dir():
        return []
    dates = sorted(
        path.name
        for path in log_root.iterdir()
        if path.is_dir() and _DATE_DIR_PATTERN.fullmatch(path.name)
    )
    return dates


def list_log_files(log_root: Path, date_name: str) -> list[str]:
    """列出指定日期目录内所有已完成的 H5，最新文件排在前面。"""
    if not _DATE_DIR_PATTERN.fullmatch(date_name):
        return []
    date_dir = log_root / date_name
    if not date_dir.is_dir():
        return []
    return sorted(
        (
            path.name
            for path in date_dir.glob("*.h5")
            if not path.name.endswith(".partial.h5")
        ),
        reverse=True,
    )


def resolve_log_file(log_root: Path, date_name: str, file_name: str) -> Path:
    """Resolve an H5 exposed by ``list_log_files``; reject arbitrary paths."""
    if file_name not in list_log_files(log_root, date_name):
        raise FileNotFoundError(f"Completed H5 log not found: {date_name}/{file_name}")
    return log_root / date_name / file_name


def pick_latest_h5(log_root: Path = DEFAULT_LOG_ROOT) -> Path:
    """选最近的日期目录里最新时间的 .h5 文件（排除 .partial.h5 未完成文件）。

    目录结构: log_root/YYYY-MM-DD/themis_....h5
    返回具体 h5 文件路径；找不到则抛 FileNotFoundError。
    """
    dates = list_log_dates(log_root)
    if not dates:
        raise FileNotFoundError(f"No dated log dir found under {log_root}")

    # 从最近的日期目录往前找，取第一个有 .h5 文件的
    for date_name in reversed(dates):
        date_dir = log_root / date_name
        h5_files = sorted(
            path
            for path in date_dir.glob("*.h5")
            if not path.name.endswith(".partial.h5")  # 排除正在记录的未完成文件
        )
        if h5_files:
            # 最新时间 = 文件名时间戳最大（文件名形如 themis_YYYY-MM-DD_HH-MM-SS-ffffff_pid.h5）
            return h5_files[-1]

    raise FileNotFoundError(f"No completed .h5 log found under {log_root}")


def main() -> None:
    parser = argparse.ArgumentParser(description="THEMIS log replay WebSocket server")
    parser.add_argument("--log-root", default=str(DEFAULT_LOG_ROOT),
                        help="Root directory containing dated log directories")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9007)
    args = parser.parse_args()

    log_root = Path(args.log_root)

    # 启动时打印所有日期目录
    dates = list_log_dates(log_root)
    print(f"[LOG_REPLAY] Log root: {log_root}")
    print(f"[LOG_REPLAY] Found {len(dates)} dated log dir(s): {dates}")

    # 默认读取最近日期目录中、文件名时间最新的已完成 H5。
    h5_file = pick_latest_h5(log_root)
    print(f"[LOG_REPLAY] Selected: {h5_file}")

    import uvicorn

    app = create_app(str(h5_file))
    uvicorn.run(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
