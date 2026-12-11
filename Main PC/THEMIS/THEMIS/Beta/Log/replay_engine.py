"""Replay control engine for THEMIS log replay.

Phase 2 of the replay-server PRD (``Log/test.md``).

The engine owns only the *virtual clock* state machine.  It does not read
HDF5 files, push data over the network, or track wall-clock time itself —
callers pass the real elapsed time into :meth:`ReplayEngine.update`.
"""

from __future__ import annotations

from typing import Any

#: Allowed playback-speed range (PRD: "supports 0.1 .. 10.0 dynamic adjust").
MIN_SPEED = 0.1
MAX_SPEED = 10.0


class ReplayEngine:
    """State machine for replay time, speed and play/pause.

    Parameters
    ----------
    total_duration:
        Total log duration in seconds (``H5Provider.total_duration``).
    initial_time:
        Relative start time in seconds (default 0.0).
    """

    def __init__(
        self,
        total_duration: float,
        initial_time: float = 0.0,
    ) -> None:
        if total_duration < 0:
            raise ValueError("total_duration must be non-negative")
        self._total_duration = float(total_duration)
        self._speed: float = 1.0
        self._is_playing: bool = False
        self._ended: bool = False
        self._current_time: float = self._clamp(float(initial_time))

    # -- properties --------------------------------------------------------

    @property
    def current_time(self) -> float:
        """Current replay position in relative seconds."""
        return self._current_time

    @property
    def speed(self) -> float:
        """Playback speed factor (0.1 .. 10.0)."""
        return self._speed

    @speed.setter
    def speed(self, value: float) -> None:
        value = float(value)
        if value <= 0:
            raise ValueError("speed must be positive")
        self._speed = min(MAX_SPEED, max(MIN_SPEED, value))

    @property
    def is_playing(self) -> bool:
        """Whether the virtual clock is advancing."""
        return self._is_playing

    @property
    def ended(self) -> bool:
        """True once playback has reached the end of the log."""
        return self._ended

    @property
    def total_duration(self) -> float:
        return self._total_duration

    @property
    def progress(self) -> float:
        """Playback progress in ``[0.0, 1.0]``."""
        if self._total_duration == 0:
            return 0.0
        return self._current_time / self._total_duration

    # -- control -----------------------------------------------------------

    def update(self, real_dt: float) -> float:
        """Advance the clock by ``real_dt * speed`` seconds.

        Returns the new :attr:`current_time`.  Reaching the end clamps the
        time, pauses playback, and sets :attr:`ended`.
        """
        if not self._is_playing or self._ended:
            return self._current_time

        self._current_time = self._clamp(
            self._current_time + float(real_dt) * self._speed
        )
        if self._current_time >= self._total_duration:
            self._is_playing = False
            self._ended = True
        return self._current_time

    def seek(self, value: float) -> float:
        """Jump to ``value`` relative seconds (clamped to valid range).

        Seeking clears the :attr:`ended` flag but does not change play state.
        """
        self._current_time = self._clamp(float(value))
        self._ended = False
        return self._current_time

    def play(self) -> None:
        """Start or resume playback."""
        if self._ended:
            # Restarting from the end rewinds to the beginning.
            self._current_time = 0.0
            self._ended = False
        self._is_playing = True

    def pause(self) -> None:
        """Pause playback without changing the position."""
        self._is_playing = False

    def toggle(self) -> None:
        if self._is_playing:
            self.pause()
        else:
            self.play()

    def reset(self, initial_time: float = 0.0) -> None:
        """Stop and rewind to ``initial_time``."""
        self._is_playing = False
        self._ended = False
        self._current_time = self._clamp(float(initial_time))

    # -- helpers -----------------------------------------------------------

    def _clamp(self, value: float) -> float:
        return min(self._total_duration, max(0.0, value))

    def __repr__(self) -> str:
        return (
            f"ReplayEngine(t={self._current_time:.3f}, "
            f"speed={self._speed}, playing={self._is_playing}, "
            f"ended={self._ended}, progress={self.progress:.3f})"
        )
