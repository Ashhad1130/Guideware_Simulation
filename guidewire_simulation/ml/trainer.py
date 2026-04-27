"""Training loop for the displacement model."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from typing import Optional

import torch
import torch.nn as nn
from torch.utils.data import DataLoader, random_split

from .dataset import GuidewireDataset
from .model import DisplacementMLP


@dataclass
class TrainConfig:
    batch_size: int = 64
    epochs: int = 30
    learning_rate: float = 1e-3
    hidden_dim: int = 256
    num_layers: int = 4
    val_split: float = 0.1
    device: str = "cpu"
    checkpoint: str = "outputs/model.pt"


def train_model(jsonl_path: str, cfg: TrainConfig) -> dict:
    dataset = GuidewireDataset(jsonl_path)
    n_val = max(1, int(len(dataset) * cfg.val_split))
    n_train = len(dataset) - n_val
    train_ds, val_ds = random_split(
        dataset, [n_train, n_val],
        generator=torch.Generator().manual_seed(42),
    )
    train_loader = DataLoader(train_ds, batch_size=cfg.batch_size, shuffle=True)
    val_loader = DataLoader(val_ds, batch_size=cfg.batch_size)

    device = torch.device(cfg.device)
    model = DisplacementMLP(
        input_dim=dataset.input_dim,
        output_dim=dataset.output_dim,
        hidden_dim=cfg.hidden_dim,
        num_layers=cfg.num_layers,
    ).to(device)

    opt = torch.optim.Adam(model.parameters(), lr=cfg.learning_rate)
    loss_fn = nn.MSELoss()

    history = {"train": [], "val": []}
    best_val = float("inf")
    os.makedirs(os.path.dirname(os.path.abspath(cfg.checkpoint)) or ".", exist_ok=True)

    for epoch in range(1, cfg.epochs + 1):
        model.train()
        train_loss = _run_epoch(model, train_loader, loss_fn, device, opt)
        model.eval()
        with torch.no_grad():
            val_loss = _run_epoch(model, val_loader, loss_fn, device, None)

        history["train"].append(train_loss)
        history["val"].append(val_loss)
        print(f"epoch {epoch:3d}/{cfg.epochs}  train_loss={train_loss:.6f}  val_loss={val_loss:.6f}")

        if val_loss < best_val:
            best_val = val_loss
            torch.save(
                {
                    "model_state": model.state_dict(),
                    "config": cfg.__dict__,
                    "dataset_stats": dataset.stats,
                    "input_dim": dataset.input_dim,
                    "output_dim": dataset.output_dim,
                },
                cfg.checkpoint,
            )

    summary = {
        "best_val_loss": best_val,
        "final_train_loss": history["train"][-1],
        "final_val_loss": history["val"][-1],
        "checkpoint": cfg.checkpoint,
        "history": history,
    }
    with open(os.path.splitext(cfg.checkpoint)[0] + "_history.json", "w") as f:
        json.dump(summary, f, indent=2)
    return summary


def _run_epoch(model, loader, loss_fn, device, opt):
    total = 0.0
    count = 0
    for x, y in loader:
        x = x.to(device)
        y = y.to(device)
        pred = model(x)
        loss = loss_fn(pred, y)
        if opt is not None:
            opt.zero_grad()
            loss.backward()
            opt.step()
        total += loss.item() * x.size(0)
        count += x.size(0)
    return total / max(count, 1)
