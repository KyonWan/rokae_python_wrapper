"""Cartesian pose FIR filters (end@base)."""

from __future__ import annotations

from typing import List

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation as R

from .joint_fir_filter import SlideWindowFilter



class CartPosFirFilter:
    """Two-stage FIR filter for Cartesian pose commands (end@base).

    Translation ``[x, y, z]``: dual sliding-window FIR on position increments.
    Rotation ``[rx, ry, rz]`` (xyz Euler): dual FIR on SO(3) rotvec increments so
    orientation is smoothed on the geodesic rather than in Euler space.
    """

    def __init__(self, init_pos: NDArray[np.float64], window_sizes: List[int]) -> None:
        if len(window_sizes) != 2:
            raise ValueError("window_sizes must contain exactly two values")

        init_pos = np.asarray(init_pos, dtype=np.float64).reshape(6)
        self._trans_filter1 = SlideWindowFilter(window_sizes[0])
        self._trans_filter2 = SlideWindowFilter(window_sizes[1])
        self._rot_filter1 = SlideWindowFilter(window_sizes[0])
        self._rot_filter2 = SlideWindowFilter(window_sizes[1])
        self._last_pos_in: NDArray[np.float64] = init_pos.copy()
        self._last_pos_out: NDArray[np.float64] = init_pos.copy()
        self._last_pos_out_stage1: NDArray[np.float64] = init_pos.copy()
        self._last_R_in: R = R.from_euler("xyz", init_pos[3:], degrees=False)
        self._last_R_out: R = R.from_euler("xyz", init_pos[3:], degrees=False)
        self._last_R_out_stage1: R = R.from_euler("xyz", init_pos[3:], degrees=False)

    def update(self, cart_pos: NDArray[np.float64]) -> NDArray[np.float64]:
        _, pos_out = self.update_with_stages(cart_pos)
        return pos_out

    def update_with_stages(
        self, cart_pos: NDArray[np.float64]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Return ``(after_filter1, after_filter2)`` pose outputs."""
        cart_pos = np.asarray(cart_pos, dtype=np.float64).reshape(6)

        delta_trans_in = cart_pos[:3] - self._last_pos_in[:3]
        delta_trans_1 = self._trans_filter1.filter(delta_trans_in)
        delta_trans_out = self._trans_filter2.filter(delta_trans_1)
        trans_stage1 = self._last_pos_out_stage1[:3] + delta_trans_1
        trans_out = self._last_pos_out[:3] + delta_trans_out

        R_in = R.from_euler("xyz", cart_pos[3:], degrees=False)
        rotvec_delta_in = (self._last_R_in.inv() * R_in).as_rotvec()
        rotvec_delta_1 = self._rot_filter1.filter(rotvec_delta_in)
        rotvec_delta_out = self._rot_filter2.filter(rotvec_delta_1)
        R_stage1 = self._last_R_out_stage1 * R.from_rotvec(rotvec_delta_1)
        R_out = self._last_R_out * R.from_rotvec(rotvec_delta_out)
        rot_stage1 = R_stage1.as_euler("xyz", degrees=False)
        rot_out = R_out.as_euler("xyz", degrees=False)

        pos_stage1 = np.concatenate([trans_stage1, rot_stage1])
        pos_out = np.concatenate([trans_out, rot_out])

        self._last_pos_in = cart_pos.copy()
        self._last_pos_out = pos_out.copy()
        self._last_pos_out_stage1 = pos_stage1.copy()
        self._last_R_in = R_in
        self._last_R_out = R_out
        self._last_R_out_stage1 = R_stage1
        return pos_stage1, pos_out

    def reset(self, init_pos: NDArray[np.float64]) -> None:
        init_pos = np.asarray(init_pos, dtype=np.float64).reshape(6)
        self._trans_filter1.reset()
        self._trans_filter2.reset()
        self._rot_filter1.reset()
        self._rot_filter2.reset()
        self._last_pos_in = init_pos.copy()
        self._last_pos_out = init_pos.copy()
        self._last_pos_out_stage1 = init_pos.copy()
        self._last_R_in = R.from_euler("xyz", init_pos[3:], degrees=False)
        self._last_R_out = R.from_euler("xyz", init_pos[3:], degrees=False)
        self._last_R_out_stage1 = R.from_euler("xyz", init_pos[3:], degrees=False)

    def sync_output(self, cart_pos: NDArray[np.float64]) -> None:
        cart_pos = np.asarray(cart_pos, dtype=np.float64).reshape(6)
        self._last_pos_out = cart_pos.copy()
        self._last_R_out = R.from_euler("xyz", cart_pos[3:], degrees=False)
