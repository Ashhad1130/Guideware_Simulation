"""Train the displacement MLP on the generated dataset."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ml.trainer import TrainConfig, train_model


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(ROOT / "config.yaml"))
    parser.add_argument("--dataset", default=None, help="Override dataset path")
    parser.add_argument("--checkpoint", default=None, help="Override checkpoint path")
    args = parser.parse_args()

    with open(args.config, "r") as f:
        cfg = yaml.safe_load(f)

    ds_path = args.dataset or os.path.join(ROOT, cfg["dataset"]["output_file"])
    if not os.path.exists(ds_path):
        raise FileNotFoundError(
            f"Dataset not found at {ds_path}. Run `python scripts/generate_dataset.py` first."
        )

    t_cfg = cfg["training"]
    train_cfg = TrainConfig(
        batch_size=t_cfg["batch_size"],
        epochs=t_cfg["epochs"],
        learning_rate=float(t_cfg["learning_rate"]),
        hidden_dim=t_cfg["hidden_dim"],
        num_layers=t_cfg["num_layers"],
        val_split=t_cfg["val_split"],
        device=t_cfg["device"],
        checkpoint=args.checkpoint or os.path.join(ROOT, t_cfg["checkpoint"]),
    )

    summary = train_model(ds_path, train_cfg)
    print("\nTraining complete.")
    print(f"best_val_loss     = {summary['best_val_loss']:.6f}")
    print(f"final_train_loss  = {summary['final_train_loss']:.6f}")
    print(f"final_val_loss    = {summary['final_val_loss']:.6f}")
    print(f"checkpoint        = {summary['checkpoint']}")


if __name__ == "__main__":
    main()
