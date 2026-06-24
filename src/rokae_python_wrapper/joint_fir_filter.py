"""Joint position FIR filters."""

from __future__ import annotations

from typing import List, Union

import numpy as np
from numpy.typing import NDArray


class SlideWindowFilter:
    """Sliding-window moving average with zero-padding during warmup."""

    def __init__(self, window_size: int) -> None:
        if window_size <= 0:
            raise ValueError("window_size must be positive")

        self._window_size: int = window_size
        self._buffer: List[NDArray[np.float64]] = []
        self._sum: Union[float, NDArray[np.float64]] = 0.0
        self._average: Union[float, NDArray[np.float64]] = 0.0

    def filter(self, data: NDArray[np.float64]) -> NDArray[np.float64]:
        self._buffer.append(data.copy())
        self._sum = self._sum + data

        if len(self._buffer) > self._window_size:
            self._sum = self._sum - self._buffer.pop(0)

        self._average = self._sum / self._window_size
        return np.array(self._average, dtype=np.float64)

    def reset(self) -> None:
        self._buffer.clear()
        self._sum = 0.0
        self._average = 0.0


class JointPosFirFilter:
    """Two-stage FIR filter for joint position commands.

    The filter smooths joint position increments and integrates the filtered
    increments back into joint position, matching the reference planner method.
    """

    def __init__(self, init_pos: NDArray[np.float64], window_sizes: List[int]) -> None:
        if len(window_sizes) != 2:
            raise ValueError("window_sizes must contain exactly two values")

        init_pos = np.array(init_pos, dtype=np.float64)
        self._filter1 = SlideWindowFilter(window_sizes[0])
        self._filter2 = SlideWindowFilter(window_sizes[1])
        self._last_pos_in: NDArray[np.float64] = init_pos.copy()
        self._last_pos_out: NDArray[np.float64] = init_pos.copy()

    def update(self, joint_pos: NDArray[np.float64]) -> NDArray[np.float64]:
        joint_pos = np.array(joint_pos, dtype=np.float64)
        delta_pos_in = joint_pos - self._last_pos_in
        out1 = self._filter1.filter(delta_pos_in)
        delta_pos_out = self._filter2.filter(out1)
        pos_out = self._last_pos_out + delta_pos_out

        self._last_pos_in = joint_pos.copy()
        self._last_pos_out = pos_out.copy()
        return pos_out

    def reset(self, init_pos: NDArray[np.float64]) -> None:
        init_pos = np.array(init_pos, dtype=np.float64)
        self._filter1.reset()
        self._filter2.reset()
        self._last_pos_in = init_pos.copy()
        self._last_pos_out = init_pos.copy()

    def sync_output(self, joint_pos: NDArray[np.float64]) -> None:
        self._last_pos_out = np.array(joint_pos, dtype=np.float64).copy()
