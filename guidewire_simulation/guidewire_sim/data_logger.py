"""JSONL logger for guidewire training samples."""

from __future__ import annotations

import json
import os
from typing import Optional

import numpy as np


class DataLogger:
    """Writes one JSON object per simulation step to a .jsonl file.

    Each record contains:
        pre:    (N,3) sphere positions before constraint correction
        disp:   (N,3) displacement vectors from the centerline collision solver
        post:   (N,3) sphere positions after constraint correction
        vessel: optional vessel centerline context (points + radii)
    """

    def __init__(self, path: str, max_samples: int = 0, include_vessel: bool = True):
        self.path = path
        self.max_samples = int(max_samples)
        self.include_vessel = include_vessel
        self.written = 0
        parent = os.path.dirname(os.path.abspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self._file = open(path, "a", buffering=1)

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def log_step(
        self,
        pre: np.ndarray,
        disp: np.ndarray,
        post: np.ndarray,
        vessel_points: Optional[np.ndarray] = None,
        vessel_radii: Optional[np.ndarray] = None,
    ) -> None:
        if self.max_samples and self.written >= self.max_samples:
            return
        record = {
            "pre": np.asarray(pre).tolist(),
            "disp": np.asarray(disp).tolist(),
            "post": np.asarray(post).tolist(),
        }
        if self.include_vessel and vessel_points is not None:
            record["vessel_points"] = np.asarray(vessel_points).tolist()
            if vessel_radii is not None:
                record["vessel_radii"] = np.asarray(vessel_radii).tolist()
        self._file.write(json.dumps(record, separators=(",", ":")))
        self._file.write("\n")
        self.written += 1
