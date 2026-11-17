#!/usr/bin/env python3
"""Reproduce local review probes and figures; does not modify control code."""
import contextlib
import os
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from datetime import datetime, timezone

os.environ.setdefault("MPLCONFIGDIR", "/tmp/auto-rudder-mmg-review-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "AR PL UMing CN", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["svg.fonttype"] = "path"


def main():
    with tempfile.TemporaryDirectory(prefix="mmg-review-") as tmp:
        binary = Path(tmp) / "probe"
        cmd = ["cc", "-std=c99", "-O2", "-I", str(ROOT / "control/include"),
               "-I", str(ROOT / "control/sim"), str(HERE / "mmg_review_probe.c"),
               "-lm", "-o", str(binary)]
        subprocess.run(cmd, check=True, capture_output=True, text=True)
        probe = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    (HERE / "probe_output.txt").write_text(probe)

    spec = importlib.util.spec_from_file_location("review_cross_check",
                                                 ROOT / "control/tools/cross_check_mmg.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    keys = ["advance_m", "tactical_m", "steady_diameter_m", "r_prime_steady", "u_steady_mps"]
    keys += [f"{p}_overshoot_deg_{z}" for p in ("first", "second") for z in (10, 20)]
    module.shipmmg_ref = lambda py: dict.fromkeys(keys, float("nan"))
    module.run_xcheck = lambda exe, case: dict.fromkeys(
        keys + ["first_overshoot_deg", "second_overshoot_deg"], 1.0)
    old_argv = sys.argv
    stream = io.StringIO()
    try:
        sys.argv = ["cross_check_mmg.py"]
        with contextlib.redirect_stdout(stream):
            nan_exit = module.main()
    finally:
        sys.argv = old_argv

    files = ["control/sim/mmg_plant.h", "control/sim/simulator.h",
             "control/sim/mmg_xcheck.h", "control/tools/cross_check_mmg.py"]
    metadata = {
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "head": subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                               capture_output=True, text=True, check=True).stdout.strip(),
        "source_sha256": {f: hashlib.sha256((ROOT / f).read_bytes()).hexdigest() for f in files},
        "c_probe_stdout": probe,
        "nan_reference_probe": {"exit_code": nan_exit, "stdout": stream.getvalue()},
        "scope": "Function-level C probes and injected Python reference metrics, not sea trials.",
    }
    (HERE / "evidence.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n")

    # Independent algebraic evaluation of the documented positive-flow formula.
    # This is a proposed numerical reformulation, not a validated physical correction.
    rho, ar, fa = 1025.0, 0.0539, 2.747
    n, dp, eta, eps, kappa, wp = 17.95, 0.216, 0.216 / 0.345, 1.09, 0.5, 0.4
    k0, k1, k2 = 0.2931, -0.2753, -0.1385
    u = np.logspace(-12, -2, 120)
    a = (1 - wp) * u
    j = a / (n * dp)
    kt = k0 + k1 * j + k2 * j * j
    ur_positive = eps * a * np.sqrt(
        eta * (1 + kappa * (np.sqrt(1 + 8 * kt / (np.pi * j * j)) - 1))**2 + 1 - eta)
    ur_reform = eps * np.sqrt(
        eta * ((1 - kappa) * a + kappa * np.sqrt(a*a + 8*kt*(n*dp)**2/np.pi))**2
        + (1 - eta) * a*a)
    ur_zero = np.sqrt(eta) * kappa * eps * 8 * k0 * n*n * dp**4 / np.pi
    ur_limit = eps * kappa * n * dp * np.sqrt(8*eta*k0/np.pi)
    factor = -(-0.5 + 0.312 * -0.464) * 7 * 0.5 * rho * ar * fa * np.sin(0.1) * np.cos(0.1)
    positive_n = factor * ur_positive**2
    reform_n = factor * ur_reform**2
    zero_n, limit_n = factor * ur_zero**2, factor * ur_limit**2
    np.savetxt(HERE / "rudder_limit_curve.csv", np.c_[u, positive_n, reform_n],
               delimiter=",", header="u_mps,current_positive_branch_Nm,reformulated_Nm",
               comments="")
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.5), layout="constrained")
    axes[0].bar(["当前 u = 0 分支", "正向 u → 0 极限"], [zero_n, limit_n],
                color=["#d55e42", "#24878a"], width=0.55)
    for x, value in enumerate([zero_n, limit_n]):
        axes[0].text(x, value + 1.8, f"{value:.3f}", ha="center", fontsize=11)
    axes[0].set_ylim(0, 88)
    axes[0].set_ylabel("舵产生的艏摇力矩 / N·m")
    axes[0].set_title("零点分支出现约 41 倍差异", fontsize=12)
    axes[1].semilogx(u, positive_n, color="#263f70", lw=2.4, label="当前 J > 0 分支")
    axes[1].semilogx(u, reform_n, "--", color="#24878a", lw=1.6, label="建议等价变形")
    axes[1].axhline(zero_n, color="#d55e42", linestyle=":", label="当前 J = 0 分支")
    axes[1].set_ylim(0, 88)
    axes[1].set_xlabel("正向纵向速度 u / (m/s)（对数轴）")
    axes[1].set_title("等价变形保持正向分支并消除 1/J²", fontsize=12)
    axes[1].legend(loc="lower right", fontsize=9)
    for ax in axes:
        ax.grid(axis="y", alpha=0.2)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("函数级复算 · KVLCC2 参数 · n = 17.95 rps · δ = 0.1 rad",
                 fontsize=13, color="#263f70")
    for suffix in ("png", "svg"):
        fig.savefig(HERE / f"fig15_rudder_limit.{suffix}", dpi=190, facecolor="white")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(11.5, 3.1), layout="constrained")
    ax.broken_barh([(0, 600)], (2.0, 0.65), facecolors="#d55e42")
    ax.broken_barh([(540, 60)], (0.9, 0.65), facecolors="#24878a")
    ax.text(15, 2.32, "Python：6000 点，[-6000:] 实际取整个 600 s", color="white", va="center")
    ax.text(330, 1.22, "C 端：末 60 s →", ha="center", va="center", color="#263f70")
    ax.set_yticks([1.22, 2.32], ["C 指标窗口", "Python 指标窗口"])
    ax.set_xlim(0, 620)
    ax.set_ylim(0.4, 3.05)
    ax.set_xlabel("仿真时间 / s")
    ax.set_title("参考值与待测值必须使用同一稳态窗口", color="#263f70", fontsize=14)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.grid(axis="x", alpha=0.2)
    for suffix in ("png", "svg"):
        fig.savefig(HERE / f"fig16_metric_window.{suffix}", dpi=190, facecolor="white")
    plt.close(fig)
    print(json.dumps({"head": metadata["head"], "nan_probe_exit": nan_exit,
                      "zero_branch_Nm": zero_n, "positive_limit_Nm": limit_n,
                      "positive_reform_max_difference": float(np.max(np.abs(positive_n-reform_n)))},
                     indent=2))


if __name__ == "__main__":
    main()
