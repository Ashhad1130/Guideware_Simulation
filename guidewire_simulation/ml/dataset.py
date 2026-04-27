"""PyTorch dataset wrapping the JSONL records emitted by DataLogger."""

from __future__ import annotations

import json
from typing import List, Optional

import numpy as np
import torch
from torch.utils.data import Dataset


class GuidewireDataset(Dataset):
    """Loads (pre, disp, post) samples and optionally includes vessel context.

    Input  : flattened pre-correction sphere positions
    Target : flattened displacement vectors to apply per sphere
    """

    def __init__(
        self,
        jsonl_path: str,
        normalize: bool = True,
        include_vessel: bool = False,
    ):
        self.jsonl_path = jsonl_path
        self.include_vessel = include_vessel
        records: List[dict] = []
        with open(jsonl_path, "r") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                records.append(json.loads(line))
        if not records:
            raise ValueError(f"{jsonl_path} contains no records")

        self.pre = np.array([r["pre"] for r in records], dtype=np.float32)
        self.disp = np.array([r["disp"] for r in records], dtype=np.float32)
        self.post = np.array([r["post"] for r in records], dtype=np.float32)

        self.num_samples, self.num_spheres, _ = self.pre.shape

        # Simple global normalization so positions are in a sane range for the MLP.
        self._pos_mean = self.pre.mean(axis=(0, 1)) if normalize else np.zeros(3, dtype=np.float32)
        self._pos_std = self.pre.std(axis=(0, 1)) + 1e-6 if normalize else np.ones(3, dtype=np.float32)
        self._disp_scale = max(float(np.abs(self.disp).max()), 1.0) if normalize else 1.0

    @property
    def input_dim(self) -> int:
        return self.num_spheres * 3

    @property
    def output_dim(self) -> int:
        return self.num_spheres * 3

    @property
    def stats(self) -> dict:
        return {
            "pos_mean": self._pos_mean.tolist(),
            "pos_std": self._pos_std.tolist(),
            "disp_scale": float(self._disp_scale),
            "num_spheres": int(self.num_spheres),
        }

    def __len__(self) -> int:
        return self.num_samples

    def __getitem__(self, idx: int):
        pre = (self.pre[idx] - self._pos_mean) / self._pos_std
        disp = self.disp[idx] / self._disp_scale
        x = torch.from_numpy(pre.reshape(-1)).float()
        y = torch.from_numpy(disp.reshape(-1)).float()
        return x, y
