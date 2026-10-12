#!/usr/bin/env python3
"""重跑审查修复后的仿真矩阵，保存原始输出、压缩 CSV、指标和独立图表。"""
import argparse
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from plot_sim import compute_metrics, load_csv


def json_safe(value):
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    if isinstance(value, np.generic):
        return json_safe(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def run_matrix(exe, output):
    output.mkdir(parents=True, exist_ok=True)
    (output / "csv").mkdir(exist_ok=True)
    (output / "logs").mkdir(exist_ok=True)
    models = [("typical", .2, 8), ("fast", .5, 3), ("slow", .1, 20)]
    cases = []
    for name, k, t in models:
        for disturbed in [False, True]:
            case = f"step_{name}_{'dist' if disturbed else 'calm'}"
            args = ["--scenario", f"step_{name}", "--seconds", "120"]
            if disturbed:
                args += ["--dist", "--sea", "1"]
            cases.append((case, "step", args))
        for mode, seconds in [("ident", 300), ("trial", 600), ("esc", 960), ("tune", 1800)]:
            cases.append((f"{mode}_{name}", mode,
                          [f"--{mode}", "--K", str(k), "--T", str(t), "--seconds", str(seconds)]))
    cases.append(("step_frequency_regression", "step",
                  ["--K", ".08", "--T", "4", "--dist", "--seconds", "120"]))
    for name in ["williamson", "uturn", "zigzag", "circles", "cloverleaf", "search"]:
        cases.append((f"maneuver_{name}", "maneuver", ["--maneuver", name]))

    results, data = [], {}
    for name, kind, args in cases:
        path = output / "csv" / f"{name}.csv"
        command = [str(exe), *args, "--out", str(path)]
        proc = subprocess.run(command, capture_output=True, text=True, timeout=60)
        text = proc.stdout + proc.stderr
        (output / "logs" / f"{name}.txt").write_text(text, encoding="utf-8")
        status = {0: "PASS", 1: "FAIL", 2: "INVALID", 3: "IO_ERROR"}.get(proc.returncode, "ERROR")
        result = {"name": name, "kind": kind, "status": status,
                  "returncode": proc.returncode, "arguments": args, "log": f"logs/{name}.txt"}
        if path.exists():
            with path.open(newline="") as fp:
                rows = list(csv.DictReader(fp))
            result["rows"] = len(rows)
            if kind == "step":
                data[name] = load_csv(path)
                result["metrics"] = compute_metrics(data[name])
            elif kind in ("tune", "maneuver"):
                # 调参 CSV 将窗末事件追加在文件尾；绘图只取时序样本。
                sample_rows = [r for r in rows if r.get("settle", "0") == "0"]
                data[name] = {key: np.array([float(r[key]) for r in sample_rows])
                              for key in rows[0]} if rows else {}
            raw = path.read_bytes()
            result["csv_sha256"] = hashlib.sha256(raw).hexdigest()
            compressed = path.with_suffix(".csv.gz")
            with compressed.open("wb") as fp:
                fp.write(gzip.compress(raw, mtime=0))
            path.unlink()
            result["csv"] = f"csv/{compressed.name}"
        elif status != "INVALID":
            result["status"] = "IO_ERROR"
        results.append(json_safe(result))
        print(f"{name}: {result['status']}", flush=True)

    validation = subprocess.run([str(exe), "--validate"], capture_output=True, text=True, timeout=60)
    (output / "logs" / "validation_matrix.txt").write_text(
        validation.stdout + validation.stderr, encoding="utf-8")
    source_root = Path(__file__).resolve().parents[1]
    source_files = sorted((source_root / "include").glob("*.h")) + sorted((source_root / "sim").glob("*.[ch]"))
    manifest = {str(p.relative_to(source_root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    report = {"binary_sha256": hashlib.sha256(exe.read_bytes()).hexdigest(),
              "source_sha256": manifest, "cases": results, "validation_exit": validation.returncode}
    (output / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    make_plots(data, output, models)
    write_report(results, output, validation.stdout)
    return 2 if any(r["status"] in ("INVALID", "IO_ERROR", "ERROR") for r in results) else 0


def make_plots(data, output, models):
    fig, axes = plt.subplots(3, 2, figsize=(13, 10), sharex=True)
    for row, (name, _, _) in enumerate(models):
        for col, disturbance in enumerate(["calm", "dist"]):
            d = data[f"step_{name}_{disturbance}"]
            ax = axes[row, col]
            ax.plot(d["t"], d["heading"], label="Heading")
            ax.plot(d["t"], d["headingRef"], "k--", label="Reference")
            ax.set(title=f"{name} / {disturbance}", ylabel="Heading (deg)", xlabel="Time (s)")
            ax.grid(alpha=.3)
            ax.legend()
    fig.tight_layout()
    fig.savefig(output / "step_responses.png", dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(13, 10))
    for ax, name in zip(axes.flat, ["williamson", "uturn", "zigzag", "circles", "cloverleaf", "search"]):
        d = data[f"maneuver_{name}"]
        # Nomoto 航向积分形成的运动学轨迹，无横荡/海流模型；全部场景为 10 kn。
        dt = np.diff(d["t"], prepend=d["t"][0])
        angle = np.deg2rad(d["heading"])
        speed = 10 * 1852 / 3600
        x, y = np.cumsum(speed * dt * np.sin(angle)), np.cumsum(speed * dt * np.cos(angle))
        ax.plot(x, y)
        ax.plot(x[0], y[0], "go", label="Start")
        ax.plot(x[-1], y[-1], "rx", label="End")
        ax.set(title=name, xlabel="East (m)", ylabel="North (m)", aspect="equal")
        ax.grid(alpha=.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(output / "maneuver_tracks.png", dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(3, 3, figsize=(15, 10))
    for col, (name, _, _) in enumerate(models):
        d = data[f"tune_{name}"]
        for row, key in enumerate(["KpCenter", "KdCenter", "lastJ"]):
            axes[row, col].plot(d["t"], d[key])
            axes[row, col].set(title=name if row == 0 else "", ylabel=key, xlabel="Time (s)")
            axes[row, col].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(output / "tuning_windows.png", dpi=160)
    plt.close(fig)


def write_report(results, output, validation):
    lines = ["# 修复后仿真结果", "", "原始日志、压缩 CSV 和源码/二进制 SHA-256 见本目录及 [summary.json](summary.json)。",
             "CSV 使用 gzip 无损压缩；PASS/FAIL 沿用实际验收结果，报告生成成功不代表所有工况达标。",
             "", "## 阶跃试验（120 s）", "", "| 场景 | 结果 | 超调 % | 调节时间 s | 稳态 σ ° | 偏差 ° | 换舵 次/min |",
             "|---|---|---:|---:|---:|---:|---:|"]
    for r in results:
        if r["kind"] != "step":
            continue
        m = r["metrics"]
        values = [m.get(k) for k in ["overshoot_pct", "settle_s", "ess_1sigma", "ess_bias", "rudder_freq"]]
        cells = [f"{v:.3f}" if isinstance(v, (float, int)) else "—" for v in values]
        lines.append(f"| [{r['name']}]({r['csv']}) | {r['status']} | " + " | ".join(cells) + " |")
    lines += ["", "![阶跃响应](step_responses.png)", "", "## 辨识、整定与机动", "", "| 场景 | 结果 | 原始日志 | CSV |", "|---|---|---|---|"]
    for r in results:
        if r["kind"] != "step":
            lines.append(f"| {r['name']} | {r['status']} | [日志]({r['log']}) | [数据]({r.get('csv', '')}) |")
    lines += ["", "![无载波中心增益与完整窗口成本](tuning_windows.png)", "",
              "![机动运动学轨迹](maneuver_tracks.png)", "", "轨迹由 Nomoto 航向、固定 10 kn 速度积分，未建模横荡和海流。",
              "", "## 完整验证矩阵原始输出", "", "```text", validation.rstrip(), "```", ""]
    (output / "README.md").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, default=Path("control/build/sim/ar_sim"))
    parser.add_argument("--out", type=Path, default=Path("docs/bugfix_validation/2026-10-12"))
    args = parser.parse_args()
    sys.exit(run_matrix(args.exe.resolve(), args.out.resolve()))
