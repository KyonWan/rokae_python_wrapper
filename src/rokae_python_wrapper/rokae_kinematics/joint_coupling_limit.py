"""Convex coupled joint-position limits represented as half-spaces."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def is_ar_robot_type(robot_type: str) -> bool:
    """Return whether an SDK ``robotInfo().type`` value identifies an AR arm."""
    normalized = str(robot_type).strip().replace(".", "").upper()
    return normalized.startswith("AR")


@dataclass(frozen=True)
class SymmetricJointCouplingLimit:
    """Symmetric J6/J7 polygon generated from two first-quadrant corners.

    ``vertices`` must contain ``[(x_top, y_max), (x_max, y_right)]`` in
    radians.  Reflection across both axes produces the full octagon.
    Half-space rows are normalized, so ``inset`` and ``margin`` are true
    angular distances in radians rather than axis-dependent coefficients.
    """

    vertices: np.ndarray
    joint_indices: tuple[int, int] = (5, 6)

    def __post_init__(self) -> None:
        vertices = np.asarray(self.vertices, dtype=np.float64).reshape(2, 2).copy()
        x_top, y_max = vertices[0]
        x_max, y_right = vertices[1]
        if not np.all(np.isfinite(vertices)):
            raise ValueError("coupling vertices must be finite")
        if not (0.0 <= x_top < x_max and 0.0 <= y_right < y_max):
            raise ValueError(
                "coupling vertices must be [(x_top,y_max),(x_max,y_right)] "
                f"with x_top<x_max and y_right<y_max, got {vertices.tolist()}"
            )
        if len(set(self.joint_indices)) != 2 or min(self.joint_indices) < 0:
            raise ValueError(f"invalid coupled joint indices: {self.joint_indices}")
        object.__setattr__(self, "vertices", vertices)

    @property
    def halfspace_matrix(self) -> np.ndarray:
        x_top, y_max = self.vertices[0]
        x_max, y_right = self.vertices[1]
        # The slanted first-quadrant edge is a*x + b*y = c.
        a = y_max - y_right
        b = x_max - x_top
        norm = float(np.hypot(a, b))
        a /= norm
        b /= norm
        return np.asarray(
            [
                [1.0, 0.0],
                [-1.0, 0.0],
                [0.0, 1.0],
                [0.0, -1.0],
                [a, b],
                [a, -b],
                [-a, b],
                [-a, -b],
            ],
            dtype=np.float64,
        )

    @property
    def halfspace_bounds(self) -> np.ndarray:
        x_top, y_max = self.vertices[0]
        x_max, y_right = self.vertices[1]
        a, b = self.halfspace_matrix[4]
        diagonal = a * x_max + b * y_right
        return np.asarray(
            [x_max, x_max, y_max, y_max, diagonal, diagonal, diagonal, diagonal],
            dtype=np.float64,
        )

    def bounds(self, inset: float = 0.0) -> np.ndarray:
        inset = float(inset)
        if inset < 0.0:
            raise ValueError(f"inset must be non-negative, got {inset}")
        bounds = self.halfspace_bounds - inset
        if np.any(bounds <= 0.0):
            raise ValueError(f"inset {inset} collapses the coupled limit polygon")
        return bounds

    def margins(self, q: np.ndarray, inset: float = 0.0) -> np.ndarray:
        q = np.asarray(q, dtype=np.float64).reshape(2)
        return self.bounds(inset) - self.halfspace_matrix @ q

    def margin(self, q: np.ndarray, inset: float = 0.0) -> float:
        """Return signed distance to the nearest polygon edge."""
        return float(np.min(self.margins(q, inset)))

    def contains(self, q: np.ndarray, inset: float = 0.0, tol: float = 1e-12) -> bool:
        return bool(np.all(self.margins(q, inset) >= -float(tol)))

    def project(self, q: np.ndarray, inset: float = 0.0) -> np.ndarray:
        """Euclidean projection of a two-joint point onto the inset polygon."""
        point = np.asarray(q, dtype=np.float64).reshape(2)
        H = self.halfspace_matrix
        h = self.bounds(inset)
        if np.all(H @ point <= h + 1e-12):
            return point.copy()

        candidates: list[np.ndarray] = []
        for row, bound in zip(H, h):
            candidate = point - ((row @ point - bound) / (row @ row)) * row
            if np.all(H @ candidate <= h + 1e-10):
                candidates.append(candidate)

        for i in range(len(H)):
            for j in range(i + 1, len(H)):
                pair = H[[i, j]]
                if abs(float(np.linalg.det(pair))) <= 1e-12:
                    continue
                candidate = np.linalg.solve(pair, h[[i, j]])
                if np.all(H @ candidate <= h + 1e-10):
                    candidates.append(candidate)

        if not candidates:
            raise RuntimeError("failed to project onto coupled joint-limit polygon")
        return min(candidates, key=lambda p: float(np.sum((p - point) ** 2))).copy()

    def inset_vertices(self, inset: float = 0.0) -> np.ndarray:
        """Return four first-quadrant boundary vertices for diagnostics."""
        h = self.bounds(inset)
        H = self.halfspace_matrix
        x_max = h[0]
        y_max = h[2]
        a, b = H[4]
        diagonal = h[4]
        y_right = (diagonal - a * x_max) / b
        x_top = (diagonal - b * y_max) / a
        return np.asarray(
            [[x_max, 0.0], [x_max, y_right], [x_top, y_max], [0.0, y_max]],
            dtype=np.float64,
        )

    def to_dict(self, *, safe_inset: float, ik_inset: float) -> dict:
        return {
            "type": "symmetric_halfspace_polygon",
            "joint_indices": list(self.joint_indices),
            "vertices": self.vertices.tolist(),
            "halfspace_matrix": self.halfspace_matrix.tolist(),
            "halfspace_bounds": self.halfspace_bounds.tolist(),
            "safe_inset": float(safe_inset),
            "ik_inset": float(ik_inset),
        }

    @classmethod
    def from_dict(cls, value: dict) -> "SymmetricJointCouplingLimit":
        if value.get("type") != "symmetric_halfspace_polygon":
            raise ValueError(f"unsupported coupling-limit type: {value.get('type')!r}")
        return cls(
            np.asarray(value["vertices"], dtype=np.float64),
            tuple(int(i) for i in value.get("joint_indices", (5, 6))),
        )
