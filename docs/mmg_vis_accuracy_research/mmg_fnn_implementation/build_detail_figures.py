#!/usr/bin/env python3
"""Render detailed engineering diagrams for the proposed MMG + FNN workflow.

All figures are schematics, with no measured performance or operational claims.
Run independently; this script does not execute the original figure generator.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch


OUT = Path(__file__).resolve().parent / "figures"
OUT.mkdir(parents=True, exist_ok=True)
NAVY, TEAL, ORANGE, INK = "#12324a", "#148a84", "#dc792d", "#18394a"
PALE, WARM, GREY = "#eaf4f3", "#fff2e5", "#edf2f5"
plt.rcParams.update({"font.family": "Noto Sans CJK SC", "font.size": 12,
                     "svg.fonttype": "path", "figure.facecolor": "white",
                     "savefig.facecolor": "white"})


def canvas(title, subtitle):
    fig, ax = plt.subplots(figsize=(10, 6))
    fig.subplots_adjust(left=.025, right=.975, bottom=.055, top=.865)
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5)
    ax.axis("off")
    fig.text(.035, .96, title, fontsize=16, weight="bold", color=NAVY, va="top")
    fig.text(.035, .909, subtitle, fontsize=11, color=INK, va="top")
    return fig, ax


def box(ax, x, y, w, h, text, color=NAVY, fill=GREY, fs=11.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h,
                 boxstyle="round,pad=0.035,rounding_size=0.09",
                 linewidth=1.4, edgecolor=color, facecolor=fill))
    return ax.text(x+w/2, y+h/2, text, ha="center", va="center",
                   fontsize=fs, color=color, linespacing=1.4)


def arrow(ax, a, b, color=NAVY, dashed=False):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=13,
                 linewidth=1.6, color=color, linestyle="--" if dashed else "-"))


def route(ax, points, color=NAVY, dashed=False):
    for a, b in zip(points[:-2], points[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=1.4,
                ls="--" if dashed else "-")
    arrow(ax, points[-2], points[-1], color, dashed)


def text(ax, x, y, label, fs=11, color=INK, **kwargs):
    return ax.text(x, y, label, fontsize=fs, color=color, va="center", **kwargs)


def save(fig, name):
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    bounds = fig.bbox
    for item in fig.findobj(match=matplotlib.text.Text):
        if item.get_visible() and item.get_text():
            extent = item.get_window_extent(renderer=renderer)
            if (extent.x0 < -1 or extent.y0 < -1
                    or extent.x1 > bounds.x1+1 or extent.y1 > bounds.y1+1):
                raise RuntimeError(f"{name}: text outside figure: {item.get_text()!r}")
    fig.savefig(OUT / f"{name}.svg")
    fig.savefig(OUT / f"{name}.png", dpi=180)
    plt.close(fig)


# 09: distinguish causal inputs, future supervision, and input-policy assumptions.
fig, ax = canvas("时间同步、因果输入与未来标签",
                 "拟议数据契约；窗口不得跨航次、分区、重启或长缺口")
box(ax, .15, 3.95, 2.05, .72, "各源采样时钟\nIMU / GNSS / 执行器")
box(ax, 2.65, 3.95, 2.0, .72, "分段时钟映射\nt_ref = a × t_src + b", TEAL, PALE)
box(ax, 5.1, 3.95, 2.0, .72, "时间对齐与质量标记\n统一参考时间轴", TEAL, PALE)
box(ax, 7.55, 3.95, 2.25, .72, "按航次划分后取窗\n保留原始记录索引")
for a, b in [((2.2, 4.31), (2.65, 4.31)), ((4.65, 4.31), (5.1, 4.31)),
             ((7.1, 4.31), (7.55, 4.31))]:
    arrow(ax, a, b)
ax.axvspan(.35, 2.35, ymin=.39, ymax=.67, color=PALE, zorder=0)
ax.axvspan(2.35, 9.55, ymin=.39, ymax=.67, color=WARM, zorder=0)
text(ax, 1.3, 3.15, "因果输入与初态", color=TEAL, ha="center")
text(ax, 6.0, 3.15, "严格未来监督：target[h−1] = x[k+h]", color=ORANGE, ha="center")
arrow(ax, (.45, 2.65), (9.55, 2.65))
ticks = [(1.0, "k−1"), (2.35, "k / t0"), (3.75, "k+1"),
         (5.15, "k+2"), (7.15, "…"), (9.0, "k+T")]
for x, label in ticks:
    ax.plot([x, x], [2.51, 2.79], lw=1.4, color=NAVY)
    text(ax, x, 2.27, label, ha="center")
ax.plot([2.35, 2.35], [1.95, 3.42], ls="--", lw=1.5, color=ORANGE)
box(ax, .3, .85, 2.7, .82, "输入仅用 t0 时已到达的数据\n禁止未来平滑值进入初态", TEAL, PALE, 11)
box(ax, 3.6, .85, 5.95, .82, "预测区间 [k+h−1, k+h)：使用对应 a[k+h−1]\n辨识可回放未来实测输入；部署按计划 / 执行器模型", ORANGE, WARM, 11)
text(ax, .35, .28, "对照检查：第 1 个损失对应 x[k+1]，不能将 x[k] 当作未来标签。", fs=11)
save(fig, "09_time_alignment")


# 10: RK4 stages share parameters; the macro rollout keeps state gradients.
fig, ax = canvas("可微 RK4 与多步反向传播",
                 "拟议计算图；冻结物理参数仍保留物理项对状态的导数，各阶段共享 FNN 参数 θ")
box(ax, .2, 3.62, 1.15, .64, "状态 x[m]", TEAL, PALE)
box(ax, 1.82, 3.62, 3.18, .64, "可微积分 Φ：若干 RK4 子步", TEAL, PALE)
box(ax, 5.47, 3.62, 1.23, .64, "状态 x[m+1]", TEAL, PALE, 10.5)
box(ax, 7.17, 3.62, 1.1, .64, "…")
box(ax, 8.74, 3.62, 1.05, .64, "状态 x_T", TEAL, PALE)
for a, b in [((1.35, 3.94), (1.82, 3.94)), ((5.0, 3.94), (5.47, 3.94)),
             ((6.7, 3.94), (7.17, 3.94)), ((8.27, 3.94), (8.74, 3.94))]:
    arrow(ax, a, b)
box(ax, 5.47, 2.57, 1.23, .58, "有效标签误差", ORANGE, WARM, 11)
box(ax, 8.54, 2.57, 1.25, .58, "有效标签误差", ORANGE, WARM, 11)
arrow(ax, (6.085, 3.62), (6.085, 3.15), ORANGE)
arrow(ax, (9.25, 3.62), (9.165, 3.15), ORANGE)
text(ax, 7.75, 2.87, "+ … +", color=ORANGE, ha="center", fs=12)
box(ax, .2, .8, 4.75, 2.32,
    "一个子步：步长 h，起始状态 x\n"
    "k1 = fθ(x, a1)\n"
    "k2 = fθ(x + h k1 / 2, a2)\n"
    "k3 = fθ(x + h k2 / 2, a3)\n"
    "k4 = fθ(x + h k3, a4)\n"
    "x_next = x + h (k1 + 2k2 + 2k3 + k4) / 6",
    TEAL, PALE, 11.2)
box(ax, 5.47, .8, 4.32, .95,
    "总损失 L：归一化状态误差\n+ 残差正则 + 权重正则", ORANGE, WARM)
route(ax, [(6.085, 2.57), (6.085, 2.16), (7.63, 2.16), (7.63, 1.75)], ORANGE)
route(ax, [(9.165, 2.57), (9.165, 2.16), (7.63, 2.16)], ORANGE)
route(ax, [(9.79, 1.28), (9.94, 1.28), (9.94, 4.69), (.77, 4.69), (.77, 4.26)], ORANGE, True)
text(ax, 5.1, 4.69, "反向穿过全部滚动状态与 RK 阶段；中途不 detach()", color=ORANGE,
     ha="center", fs=11, bbox={"facecolor": "white", "edgecolor": "none", "pad": 2})
text(ax, .25, .28, "不对物理 RHS 使用 no_grad；a1…a4 遵循阶段输入契约，训练时门控 α = 1。", fs=11)
save(fig, "10_differentiable_rollout")


# 11: ordinary model OOD suppresses residuals, hard failures invalidate the job.
fig, ax = canvas("三道检查、门控与预测发布",
                 "拟议运行流程；每个 RK 阶段重新检查物理状态与残差，发布前再检查任务有效性")
box(ax, .15, 3.9, 2.3, .76, "① 输入质量\n完整 / 有限 / 时间有效")
box(ax, 3.0, 3.9, 2.3, .76, "② 物理有效域\n船速 / 姿态 / 推进工况", TEAL, PALE)
box(ax, 5.85, 3.9, 3.95, .76, "③ 网络覆盖与数值\n输入覆盖 + kNN 距离 + 输出有限性", ORANGE, WARM)
arrow(ax, (2.45, 4.28), (3.0, 4.28))
arrow(ax, (5.3, 4.28), (5.85, 4.28))
box(ax, .15, 2.42, 2.3, .79, "缺失 / 过期 / 非有限\nINVALID / STALE", ORANGE, WARM, 11)
box(ax, 3.0, 2.42, 2.3, .79, "物理超域\nPHYSICS_OOD", ORANGE, WARM, 11)
arrow(ax, (1.3, 3.9), (1.3, 3.21), ORANGE)
arrow(ax, (4.15, 3.9), (4.15, 3.21), ORANGE)
box(ax, 5.85, 2.42, 1.85, .79, "域内 / 过渡区\n有界残差 × α", TEAL, PALE, 11)
box(ax, 8.15, 2.42, 1.65, .79, "普通 OOD\n该阶段残差 = 0", ORANGE, WARM, 11)
arrow(ax, (6.77, 3.9), (6.77, 3.21), TEAL)
arrow(ax, (8.975, 3.9), (8.975, 3.21), ORANGE)
box(ax, .15, .9, 5.15, .82, "中止任务；不发布为有效预测\n模型损坏 / 非有限输出 / 超时也进入失效分支", ORANGE, WARM, 11)
route(ax, [(1.3, 2.42), (1.3, 1.72)], ORANGE)
route(ax, [(4.15, 2.42), (4.15, 1.72)], ORANGE)
box(ax, 5.85, .9, 3.95, .82, "完整积分并通过最终检查 → 发布\n同时记录版本、时间、门控范围与原因位", TEAL, PALE, 11)
route(ax, [(6.77, 2.42), (6.77, 1.72)], TEAL)
route(ax, [(8.975, 2.42), (8.975, 1.72)], TEAL)
text(ax, .2, .28, "混合轨迹中途关闭残差仍是混合轨迹；纯 MMG 必须从同一初态全程零残差另算。", fs=11)
save(fig, "11_runtime_checks")


# 12: model package changes happen outside a job; shadow acceptance is not control approval.
fig, ax = canvas("模型包冻结、验收、切换与回滚",
                 "拟议发布流程；此处切换仅指预测模块版本，接入闭环控制需另行验证")
box(ax, .15, 3.78, 2.0, .9, "① 冻结并校准\n物理 / 权重 / 特征\nOOD 门限与参考库", TEAL, PALE, 11)
box(ax, 2.7, 3.78, 2.0, .9, "② 导出原子模型包\nschema / 单位 / 哈希\n版本与 golden vectors", TEAL, PALE, 11)
box(ax, 5.25, 3.78, 2.0, .9, "③ 加载到候选槽\n完整性 / 维数 / 有限性\n平台推理一致性", NAVY, GREY, 11)
box(ax, 7.8, 3.78, 2.0, .9, "④ 独立影子验收\n精度 / 超域 / 故障\n目标机延迟与资源", NAVY, GREY, 11)
for x in [2.15, 4.7, 7.25]:
    arrow(ax, (x, 4.23), (x+.55, 4.23))
box(ax, 5.25, 1.92, 4.55, .9, "⑤ 验收通过：在预测任务边界原子切换\n前一任务结束后切换；下一任务固定新版本", TEAL, PALE, 11.5)
arrow(ax, (8.8, 3.78), (8.8, 2.82), TEAL)
text(ax, 9.0, 3.3, "通过", color=TEAL, fs=11)
box(ax, .15, 1.92, 4.55, .9, "未通过：记录证据，保留当前已验收模型\n网络 / 特征 / 参考库变化 → 重新标定 OOD", ORANGE, WARM, 11.5)
route(ax, [(6.25, 3.78), (6.25, 3.28), (2.42, 3.28), (2.42, 2.82)], ORANGE)
route(ax, [(7.8, 4.05), (7.48, 4.05), (7.48, 3.28), (6.25, 3.28)], ORANGE)
text(ax, 4.75, 3.28, "任一失败", color=ORANGE, ha="center", fs=11,
     bbox={"facecolor": "white", "edgecolor": "none", "pad": 2})
box(ax, 5.25, .45, 4.55, .82, "⑥ 持续审计：版本 / 误差 / 门控 / 时限\n触发回滚 → 最后已验收且仍适用的模型包", ORANGE, WARM, 11)
arrow(ax, (7.52, 1.92), (7.52, 1.27))
box(ax, .15, .45, 4.55, .82, "回滚后仍检查输入与物理有效域\n不存在适用版本时，显式返回预测不可用", ORANGE, WARM, 11)
arrow(ax, (5.25, .86), (4.7, .86), ORANGE)
save(fig, "12_model_lifecycle")

print(f"Generated 4 detailed SVG + 4 PNG in {OUT}")
