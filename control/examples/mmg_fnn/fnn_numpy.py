#!/usr/bin/env python3
"""Train a 5-32-32-3 force-residual FNN on synthetic data; NumPy only.

This is a network-building example, not an MMG implementation or vessel model.
Units: inputs m/s, m/s, rad/s, rad, rev/s; outputs N, N, N*m.
"""
import argparse
import json
from pathlib import Path

import numpy as np

FEATURES = ("u_water_mps", "v_water_mps", "r_radps",
            "rudder_actual_rad", "shaft_rps")
OUTPUTS = ("delta_X_N", "delta_Y_N", "delta_N_Nm")
# Teaching scales only. A real vessel needs independently justified scales.
SCALE = np.array([20000.0, 15000.0, 30000.0])
WEIGHTS = np.array([1.0, 1.0, 2.0])
PARAM_NAMES = ("W1", "b1", "W2", "b2", "W3", "b3")


def make_dataset(seed=7, n=6000):
    """Independent artificial samples, NOT sea-trial data or MMG labels."""
    rng = np.random.default_rng(seed)
    z = rng.uniform(-1.0, 1.0, size=(n, 5))
    x = np.column_stack((11.5 + 6.5*z[:, 0], z[:, 1],
                         0.12*z[:, 2], 0.35*z[:, 3], 12.5 + 7.5*z[:, 4]))
    u, v, r, delta, shaft = z.T
    target = np.column_stack((
        0.35*np.tanh(1.1*u - 0.3*shaft) + 0.08*v*v,
        0.30*np.tanh(0.7*v + 0.8*r + 0.6*delta) + 0.06*u*delta,
        0.35*np.tanh(0.5*v - 0.7*r + 1.2*delta) + 0.04*u*v,
    ))
    target += rng.normal(0.0, 0.01, size=target.shape)
    return x, target*SCALE


def split_indices(n, seed=42):
    """Random splitting is valid ONLY for this independent synthetic dataset."""
    order = np.random.default_rng(seed).permutation(n)
    return np.split(order, [int(0.7*n), int(0.85*n)])


class FNN:
    def __init__(self, mean, std, scale=SCALE, seed=42):
        self.mean = np.array(mean, dtype=np.float64, copy=True)
        self.std = np.array(std, dtype=np.float64, copy=True)
        self.scale = np.array(scale, dtype=np.float64, copy=True)
        if self.mean.shape != (5,) or self.std.shape != (5,) or self.scale.shape != (3,):
            raise ValueError("Expected five feature statistics and three force scales")
        if (not all(np.isfinite(a).all() for a in (self.mean, self.std, self.scale))
                or np.any(self.std <= 0) or np.any(self.scale <= 0)):
            raise ValueError("Normalization and scales must be finite; scales/std > 0")
        rng = np.random.default_rng(seed)
        # Xavier-style hidden initialization; only the final layer starts at zero.
        self.p = {
            "W1": rng.normal(0, np.sqrt(2/37), (5, 32)), "b1": np.zeros(32),
            "W2": rng.normal(0, np.sqrt(2/64), (32, 32)), "b2": np.zeros(32),
            "W3": np.zeros((32, 3)), "b3": np.zeros(3),
        }

    def forward(self, x):
        """Return normalized residual and activations needed for backpropagation."""
        x = np.asarray(x, dtype=np.float64)
        if x.ndim != 2 or x.shape[1] != 5 or not np.isfinite(x).all():
            raise ValueError("Input must have shape [batch, 5] and be finite")
        z = (x - self.mean)/self.std
        activations = [z]
        for layer in range(1, 4):
            q = activations[-1] @ self.p[f"W{layer}"] + self.p[f"b{layer}"]
            # Check before tanh: tanh(inf) being finite does not make it valid.
            if not np.isfinite(q).all():
                raise FloatingPointError("Nonfinite intermediate activation")
            activations.append(np.tanh(q))
        return activations[-1], activations

    def predict(self, x):
        return self.forward(x)[0]*self.scale

    def loss_and_grads(self, x, target_normalized, l2=1e-5):
        pred, activations = self.forward(x)
        error = pred - target_normalized
        loss = np.sum(error**2*WEIGHTS)/(len(x)*WEIGHTS.sum())
        loss += l2*sum(np.sum(self.p[k]**2) for k in ("W1", "W2", "W3"))
        grad = 2*error*WEIGHTS/(len(x)*WEIGHTS.sum())
        grads = {}
        for layer in (3, 2, 1):
            delta = grad*(1 - activations[layer]**2)
            grads[f"W{layer}"] = activations[layer-1].T @ delta + 2*l2*self.p[f"W{layer}"]
            grads[f"b{layer}"] = delta.sum(axis=0)
            grad = delta @ self.p[f"W{layer}"].T
        return float(loss), grads

    def save(self, path):
        np.savez(path, **self.p, mean=self.mean, std=self.std, scale=self.scale,
                 features=np.array(FEATURES), outputs=np.array(OUTPUTS))

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as data:
            if tuple(data["features"]) != FEATURES or tuple(data["outputs"]) != OUTPUTS:
                raise ValueError("Model feature/output schema does not match")
            model = cls(data["mean"], data["std"], data["scale"])
            for key in PARAM_NAMES:
                value = data[key]
                if value.shape != model.p[key].shape or not np.isfinite(value).all():
                    raise ValueError(f"Invalid model parameter: {key}")
                model.p[key] = value.copy()
        return model


def weighted_mse(prediction, target):
    return float(np.sum((prediction-target)**2*WEIGHTS)/(len(target)*WEIGHTS.sum()))


def train(model, x, y, train_idx, val_idx, epochs, seed=42):
    """Mini-batch Adam, validation checkpoint selection, normalized targets."""
    rng = np.random.default_rng(seed)
    target = y/model.scale
    first = {k: np.zeros_like(v) for k, v in model.p.items()}
    second = {k: np.zeros_like(v) for k, v in model.p.items()}
    step, best_loss, best, history = 0, float("inf"), None, []
    for epoch in range(1, epochs+1):
        order = rng.permutation(train_idx)
        for start in range(0, len(order), 128):
            idx = order[start:start+128]
            loss, grads = model.loss_and_grads(x[idx], target[idx])
            if not np.isfinite(loss) or not all(np.isfinite(g).all() for g in grads.values()):
                raise FloatingPointError("Nonfinite training loss/gradient")
            step += 1
            for key in PARAM_NAMES:
                first[key] = 0.9*first[key] + 0.1*grads[key]
                second[key] = 0.999*second[key] + 0.001*grads[key]**2
                m = first[key]/(1-0.9**step)
                v = second[key]/(1-0.999**step)
                model.p[key] -= 0.002*m/(np.sqrt(v)+1e-8)
        training_loss = weighted_mse(model.forward(x[train_idx])[0], target[train_idx])
        validation_loss = weighted_mse(model.forward(x[val_idx])[0], target[val_idx])
        history.append((epoch, training_loss, validation_loss))
        if validation_loss < best_loss:
            best_loss = validation_loss
            best = {k: v.copy() for k, v in model.p.items()}
        if epoch == 1 or epoch % 20 == 0 or epoch == epochs:
            print(f"epoch={epoch:3d} train_mse={training_loss:.6f} val_mse={validation_loss:.6f}")
    model.p = best
    return np.array(history)


def plot_results(out, history, target, prediction):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("Matplotlib unavailable; model and numeric results were still saved.")
        return
    fig, axes = plt.subplots(1, 4, figsize=(14, 3.3))
    axes[0].semilogy(history[:, 0], history[:, 1], label="train")
    axes[0].semilogy(history[:, 0], history[:, 2], label="validation")
    axes[0].set(xlabel="Epoch", ylabel="Normalized weighted MSE", title="Learning curve")
    axes[0].legend()
    for j, ax in enumerate(axes[1:]):
        ax.scatter(target[:, j], prediction[:, j], s=5, alpha=0.35)
        lo, hi = target[:, j].min(), target[:, j].max()
        ax.plot([lo, hi], [lo, hi], "k--", linewidth=1)
        ax.set(xlabel="Synthetic target", ylabel="FNN prediction", title=OUTPUTS[j])
    fig.suptitle("Synthetic demonstration only — not vessel validation")
    fig.tight_layout()
    fig.savefig(out/"training.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--epochs", type=int, default=120)
    parser.add_argument("--out", type=Path, default=Path("fnn_demo_output"))
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error("--epochs must be positive")
    args.out.mkdir(parents=True, exist_ok=True)
    x, y = make_dataset()
    train_idx, val_idx, test_idx = split_indices(len(x))
    # Fit only on training data. The test set never selects model weights.
    model = FNN(x[train_idx].mean(axis=0), x[train_idx].std(axis=0))
    history = train(model, x, y, train_idx, val_idx, args.epochs)
    model.save(args.out/"model.npz")
    reloaded = FNN.load(args.out/"model.npz")
    prediction = reloaded.predict(x[test_idx])
    np.testing.assert_array_equal(prediction, model.predict(x[test_idx]))
    report = {
        "data": "synthetic independent samples; not MMG/sea-trial validation",
        "architecture": [5, 32, 32, 3],
        "parameters": sum(p.size for p in model.p.values()),
        "features": FEATURES, "outputs": OUTPUTS,
        "residual_scale_demo_only": model.scale.tolist(),
        "split_sizes": [len(train_idx), len(val_idx), len(test_idx)],
        "baseline_zero_residual_rmse": np.sqrt(np.mean(y[test_idx]**2, axis=0)).tolist(),
        "fnn_residual_rmse": np.sqrt(np.mean((prediction-y[test_idx])**2, axis=0)).tolist(),
        "saturation_fraction_abs_tanh_gt_0_95": np.mean(np.abs(prediction/model.scale)>0.95, axis=0).tolist(),
        "numpy_version": np.__version__, "checkpoint_reload": "exact_match",
    }
    # 30 kn = 15.4333 m/s. All five values below are illustrative inputs.
    demo_input = np.array([[30*0.514444, 0.2, 0.01, 0.05, 12.0]])
    report["example_input"] = demo_input[0].tolist()
    report["example_predicted_residual"] = reloaded.predict(demo_input)[0].tolist()
    (args.out/"metrics.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    np.savetxt(args.out/"loss.csv", history, delimiter=",",
               header="epoch,train_weighted_mse,val_weighted_mse", comments="")
    plot_results(args.out, history, y[test_idx], prediction)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
