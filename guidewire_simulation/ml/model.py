"""Simple MLP that maps flattened sphere positions to per-sphere displacement vectors.

This is a first baseline. A GNN or transformer that uses the vessel geometry
as context would likely do substantially better; this model intentionally keeps
the architecture minimal for clarity.
"""

from __future__ import annotations

import torch
import torch.nn as nn


class DisplacementMLP(nn.Module):
    def __init__(self, input_dim: int, output_dim: int, hidden_dim: int = 256, num_layers: int = 4, dropout: float = 0.0):
        super().__init__()
        assert num_layers >= 2
        layers = [nn.Linear(input_dim, hidden_dim), nn.ReLU()]
        for _ in range(num_layers - 2):
            layers += [nn.Linear(hidden_dim, hidden_dim), nn.ReLU()]
            if dropout > 0:
                layers += [nn.Dropout(dropout)]
        layers += [nn.Linear(hidden_dim, output_dim)]
        self.net = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)
