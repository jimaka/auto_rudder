#!/usr/bin/env python3
"""Check derivatives, initialization, serialization and rejection in the example."""
import tempfile
from pathlib import Path

import numpy as np

from fnn_numpy import FNN, SCALE, make_dataset, split_indices


def main():
    x, y = make_dataset(n=40)
    train, _, _ = split_indices(len(x))
    model = FNN(x[train].mean(0), x[train].std(0))
    np.testing.assert_array_equal(model.predict(x), np.zeros_like(y))
    # Nonzero output weights exercise hidden-layer derivatives, too.
    model.p["W3"][:] = np.random.default_rng(2).normal(0, .1, model.p["W3"].shape)
    _, grads = model.loss_and_grads(x[:4], y[:4]/SCALE)
    worst = 0.0
    for key, value in model.p.items():
        for flat in (0, value.size//2, value.size-1):
            idx = np.unravel_index(flat, value.shape)
            old = value[idx]
            value[idx] = old + 1e-6
            high = model.loss_and_grads(x[:4], y[:4]/SCALE)[0]
            value[idx] = old - 1e-6
            low = model.loss_and_grads(x[:4], y[:4]/SCALE)[0]
            value[idx] = old
            numerical = (high-low)/2e-6
            worst = max(worst, abs(numerical-grads[key][idx]))
            np.testing.assert_allclose(numerical, grads[key][idx], rtol=1e-5, atol=1e-8)
    for bad in (np.array([[np.nan, 0, 0, 0, 0]]), np.zeros((1, 4))):
        try:
            model.predict(bad)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid input was accepted")
    assert (np.abs(model.predict(x)) <= SCALE).all()
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)/"model.npz"
        model.save(path)
        np.testing.assert_array_equal(model.predict(x), FNN.load(path).predict(x))
    # Finite inputs/weights can overflow before tanh; that must be rejected.
    model.p["W1"][:] = 1e308
    with np.errstate(over="ignore", invalid="ignore"):
        try:
            model.predict(np.full((1, 5), 1e308))
        except FloatingPointError:
            pass
        else:
            raise AssertionError("Intermediate overflow was not rejected")
    print(f"PASS: 18 numerical gradients, zero output initialization, bounds, "
          f"bad input/overflow rejection, checkpoint reload; max gradient error={worst:.3g}")


if __name__ == "__main__":
    main()
