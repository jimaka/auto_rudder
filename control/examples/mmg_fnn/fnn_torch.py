#!/usr/bin/env python3
"""Optional PyTorch synthetic force-residual example; not a calibrated MMG model.

Only syntax was checked when authored: PyTorch was unavailable locally.
Run with a new output directory: python fnn_torch.py --epochs 120 --out /tmp/fnn_torch
"""
import argparse
import json
from pathlib import Path

import numpy as np
try:
    import torch
    from torch import nn
except ModuleNotFoundError as exc:
    raise SystemExit("This optional example requires PyTorch; use fnn_numpy.py here.") from exc

from fnn_numpy import FEATURES, OUTPUTS, SCALE, make_dataset, split_indices


class ResidualFNN(nn.Module):
    """Raw SI features -> bounded residuals in N, N, N*m; no rudder command."""
    def __init__(self, mean=None, std=None):
        super().__init__()
        self.register_buffer("mean", torch.as_tensor(
            np.zeros(5) if mean is None else mean, dtype=torch.float32))
        self.register_buffer("std", torch.as_tensor(
            np.ones(5) if std is None else std, dtype=torch.float32))
        self.register_buffer("scale", torch.as_tensor(SCALE.copy(), dtype=torch.float32))
        self.net = nn.Sequential(nn.Linear(5, 32), nn.Tanh(), nn.Linear(32, 32),
                                 nn.Tanh(), nn.Linear(32, 3), nn.Tanh())
        nn.init.zeros_(self.net[4].weight)  # Zero residual initially; hidden layers stay random.
        nn.init.zeros_(self.net[4].bias)

    def forward(self, x):
        if x.ndim != 2 or x.shape[1] != 5 or not torch.isfinite(x).all():
            raise ValueError("Expected finite raw SI inputs with shape [N, 5].")
        h = (x - self.mean) / self.std
        for layer in self.net:
            if not torch.isfinite(h).all():
                raise FloatingPointError("Nonfinite intermediate activation.")
            h = layer(h)
        result = h * self.scale
        if not torch.isfinite(result).all():
            raise FloatingPointError("Nonfinite residual.")
        return result


def load_model(path):
    model = ResidualFNN()
    checkpoint = torch.load(path, map_location="cpu", weights_only=True)
    model.load_state_dict(checkpoint["model"])
    return model.eval(), checkpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--epochs", type=int, default=120)
    parser.add_argument("--out", type=Path, default=Path("/tmp/mmg_fnn_torch_case"))
    args = parser.parse_args()
    if args.epochs <= 0:
        parser.error("--epochs must be positive")
    torch.manual_seed(7)
    torch.set_num_threads(1)
    x_np, y_np = make_dataset(seed=7, n=6000)
    train, val, test = split_indices(len(x_np), seed=42)
    mean, std = x_np[train].mean(0), np.maximum(x_np[train].std(0), 1e-6)
    model = ResidualFNN(mean, std)
    x, y = torch.as_tensor(x_np, dtype=torch.float32), torch.as_tensor(y_np, dtype=torch.float32)
    train, val, test = (torch.as_tensor(i, dtype=torch.long) for i in (train, val, test))
    weights = torch.tensor([1., 1., 2.])

    def loss_fn(pred, target):
        return (((pred - target) / model.scale).square() * weights).sum(-1).mean() / weights.sum()

    optimizer = torch.optim.Adam(model.parameters(), lr=0.002)
    args.out.mkdir(parents=True, exist_ok=False)
    best, history = float("inf"), []
    for epoch in range(1, args.epochs + 1):
        model.train()
        total = 0.0
        order = train[torch.randperm(len(train))]
        for idx in order.split(128):
            optimizer.zero_grad(set_to_none=True)
            fit_loss = loss_fn(model(x[idx]), y[idx])
            penalty = sum(layer.weight.square().sum() for layer in model.net
                          if isinstance(layer, nn.Linear))
            loss = fit_loss + 1e-5 * penalty
            if not torch.isfinite(loss):
                raise FloatingPointError("Nonfinite training loss.")
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 10.0, error_if_nonfinite=True)
            optimizer.step()
            total += fit_loss.item() * len(idx)
        model.eval()
        with torch.no_grad():
            validation = loss_fn(model(x[val]), y[val]).item()
        if not np.isfinite(validation):
            raise FloatingPointError("Nonfinite validation loss.")
        history.append({"epoch": epoch, "train_loss": total / len(train), "val_loss": validation})
        if validation < best:
            best = validation
            torch.save({"model": model.state_dict(), "epoch": epoch, "val_loss": best}, args.out / "best.pt")
    model, checkpoint = load_model(args.out / "best.pt")  # Test only the validation-selected checkpoint.
    with torch.no_grad():
        prediction = model(x[test])
        baseline_rmse = y[test].square().mean(0).sqrt().tolist()
        fnn_rmse = (prediction - y[test]).square().mean(0).sqrt().tolist()
    report = {"data": "synthetic_force_residuals_not_sea_trials", "seed": 7, "split_seed": 42,
              "features": list(FEATURES), "outputs": list(OUTPUTS), "rmse_units": ["N", "N", "N*m"],
              "best_epoch": checkpoint["epoch"], "best_validation_loss": checkpoint["val_loss"],
              "zero_residual_rmse": baseline_rmse, "fnn_rmse": fnn_rmse,
              "example_input": x[test[:1]].tolist(), "example_residual": prediction[:1].tolist(),
              "torch_version": str(torch.__version__), "numpy_version": np.__version__}
    (args.out / "history.json").write_text(json.dumps(history, indent=2) + "\n", encoding="utf-8")
    (args.out / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
