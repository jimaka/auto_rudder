#!/usr/bin/env python3
"""Audit synthetic arithmetic and Python syntax printed in the guide.

This does not train a network, execute the PyTorch examples, validate MMG,
or benchmark any target hardware. Requires NumPy only.
"""
from pathlib import Path
import ast
import hashlib
import json
import re

import numpy as np


HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "MMG_FNN高速船舶混合模型实现文档.md"
REPORT = HERE / "example_validation.json"
results = {}


def check(name, actual, expected, atol=1e-12):
    np.testing.assert_allclose(actual, expected, rtol=1e-10, atol=atol)
    results[name] = np.asarray(actual).tolist()


def rk4(x, dt, rhs):
    k1 = rhs(x)
    k2 = rhs(x + dt * k1 / 2)
    k3 = rhs(x + dt * k2 / 2)
    k4 = rhs(x + dt * k3)
    return x + dt * (k1 + 2*k2 + 2*k3 + k4) / 6


def main():
    source = SOURCE.read_text(encoding="utf-8")
    blocks = re.findall(r"```python\n(.*?)\n```", source, re.S)
    for index, block in enumerate(blocks, 1):
        ast.parse(block, filename=f"document_python_{index}")

    check("origin_velocity_mps", .3 + 2*.02, .34)
    check("origin_moment_Nm", 500 - 2*100, 300)
    check("origin_power_W", 100*.3 + 500*.02,
          100*.34 + 300*.02)
    forces = np.array([1000., 800.])
    lateral_positions = np.array([1., -1.])
    check("twin_thrust_N_N_Nm", [forces.sum(), 0.,
          -(lateral_positions*forces).sum()], [1800., 0., -200.])
    check("diagonal_mass_acceleration", np.linalg.solve(
          np.diag([1000., 1200., 2000.]), [100., 60., 20.]),
          [.1, .05, .01])
    check("east_motion_mps", [np.cos(np.pi/2)*10,
          np.sin(np.pi/2)*10], [0., 10.])
    check("horizon_seconds", 40 * .05, 2.)
    check("rhs_evaluations", 40 * 5 * 4, 800)
    check("network_parameters", (11+1)*32 + (32+1)*32 + (32+1)*3, 1539)
    check("reference_banks_two_slots_KiB", 2*1024*(32+11)*4/1024, 344)

    pred = np.array([[[2., 4.], [4., 8.]]])
    target = np.array([[[1., 2.], [2., np.nan]]])
    mask = np.array([[[True, True], [True, False]]])
    scale = np.broadcast_to([1., 2.], pred.shape)[mask]
    weight = np.broadcast_to(np.array([1., 3.])[None, :, None], pred.shape)[mask]
    err = pred[mask] - target[mask]
    check("masked_loss", np.sum(weight*(err/scale)**2)/weight.sum(), 2.8)
    gradient = np.zeros_like(pred)
    gradient[mask] = 2*weight*err/scale**2/weight.sum()
    check("loss_analytic_gradient", gradient, [[[.4, .2], [2.4, 0.]]])
    # Independent central difference of the same documented scalar objective.
    def objective(value):
        return np.sum(weight*((value[mask]-target[mask])/scale)**2)/weight.sum()
    numerical = np.zeros_like(pred)
    for index in np.ndindex(pred.shape):
        high, low = pred.copy(), pred.copy()
        high[index] += 1e-5
        low[index] -= 1e-5
        numerical[index] = (objective(high)-objective(low))/(2e-5)
    check("loss_finite_difference_gradient", numerical, gradient, atol=1e-9)
    delta = np.deg2rad(179 - (-179))
    check("wrapped_heading_error_deg", np.rad2deg(np.arctan2(
          np.sin(delta), np.cos(delta))), -2.)

    refs = np.array([[0., 0.], [1., 0.], [0., 2.], [3., 4.]])
    distance = np.sort(np.linalg.norm(refs, axis=1))[:3]
    check("knn_mean_euclidean", distance.mean(), 1.)
    check("knn_mean_squared", (distance**2).mean(), 5/3)
    q = np.clip((np.array([0., .5, 1., 1.5, 2.])-.5)/(1.5-.5), 0., 1.)
    check("smoothstep_gate", 1-3*q*q+2*q*q*q, [1., 1., .5, 0., 0.])
    q32 = np.linspace(0, 1, 10001, dtype=np.float32)
    gate32 = np.clip((1-q32)**2*(1+2*q32), 0, 1)
    if (not np.isfinite(gate32).all() or (gate32 < 0).any()
            or (gate32 > 1).any() or (np.diff(gate32) > 0).any()):
        raise AssertionError("float32 gate violates finite/monotone/bounded contract")
    check("float32_gate_endpoint_values", gate32[[0, -1]], [1., 0.])
    results["float32_gate_points_checked"] = len(gate32)
    check("rk4_constant_derivative", rk4(np.array([1., 2.]), .1,
          lambda x: np.array([2., -3.])), [1.2, 1.7])

    report = {
        "status": "passed",
        "source_sha256": hashlib.sha256(source.encode()).hexdigest(),
        "python_blocks_syntax_checked": len(blocks),
        "synthetic_checks": results,
        "pytorch_execution": "not_performed_dependency_not_installed",
        "model_or_hardware_validation": "not_performed_document_only",
    }
    REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
