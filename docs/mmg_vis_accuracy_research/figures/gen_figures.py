# -*- coding: utf-8 -*-
"""生成《船舶 MMG 调研报告》全部配图（fig01~fig08）。
用法: python3 gen_figures.py   （输出到本脚本所在目录）
"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle, Polygon

plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'AR PL UMing CN', 'Droid Sans Fallback']
plt.rcParams['axes.unicode_minus'] = False

MAIN = '#2c5aa0'   # 主色
DARK = '#1f3a63'
MID = '#6f9bd1'
LIGHT = '#dce6f2'
LGRAY = '#eef1f5'
GRAY = '#5a6572'
EDGE = '#33506f'
INK = '#1a1a1a'

OUT = os.path.dirname(os.path.abspath(__file__))
DPI = 150
WPX = 1600  # 图宽像素


def new_canvas(wu, hu):
    """新建全幅画布，坐标系 0~wu × 0~hu，输出宽度固定 WPX 像素。"""
    fw = WPX / DPI
    fh = fw * hu / wu
    fig = plt.figure(figsize=(fw, fh), dpi=DPI)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, wu)
    ax.set_ylim(0, hu)
    ax.axis('off')
    return fig, ax


def title(ax, wu, hu, text, dy=2.6):
    ax.text(wu / 2, hu - dy, text, ha='center', va='center',
            fontsize=14, fontweight='bold', color=DARK)


def box(ax, x, y, w, h, text, fs=9.0, fc=LIGHT, ec=MAIN, lw=1.5,
        color=INK, bold=False, ha='center', ls=1.55):
    ax.add_patch(FancyBboxPatch((x, y), w, h,
                                boxstyle='round,pad=0,rounding_size=0.9',
                                fc=fc, ec=ec, lw=lw, zorder=2))
    tx = x + w / 2 if ha == 'center' else x + 1.6
    ax.text(tx, y + h / 2, text, ha=ha, va='center', fontsize=fs,
            color=color, fontweight='bold' if bold else 'normal',
            linespacing=ls, zorder=3)


def arr(ax, p1, p2, color=EDGE, lw=1.7, ls='-', rad=0.0, ms=15, style='-|>'):
    ax.add_patch(FancyArrowPatch(p1, p2, arrowstyle=style, mutation_scale=ms,
                                 color=color, lw=lw, linestyle=ls,
                                 connectionstyle=f'arc3,rad={rad}',
                                 shrinkA=0, shrinkB=0, zorder=4))


def seg(ax, pts, color=EDGE, lw=1.7, ls='-'):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=4,
            solid_capstyle='round')


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=DPI, facecolor='white')
    plt.close(fig)
    print('saved', name)


# ---------------------------------------------------------------- fig01
def fig01():
    W, H = 100, 66
    fig, ax = new_canvas(W, H)
    title(ax, W, H, 'MMG 模块化结构')

    box(ax, 2, 27, 14, 12, '输入\n舵角 δ\n转速 n', fs=9.5, fc=LGRAY, ec=GRAY)
    box(ax, 25, 46, 23, 12, '螺旋桨 P\n推力 T(J, K_T)', fs=9)
    box(ax, 25, 27, 23, 12, '舵 R\n舵力 F_N → X_R, Y_R, N_R', fs=8.5)
    box(ax, 25, 8, 23, 12, '船体 H\n水动力 X_H, Y_H, N_H', fs=9)
    box(ax, 56, 22, 24, 22,
        '求和 Σ\nX = X_H+X_P+X_R\nY = Y_H+Y_P+Y_R\nN = N_H+N_P+N_R',
        fs=8.5, fc='#e8eef7', ec=MAIN, lw=1.8, bold=False)
    box(ax, 86, 27, 13, 12, '运动状态\nu, v, r, ψ', fs=9, fc=MAIN, ec=MAIN, color='white', bold=True)
    box(ax, 52, 3, 32, 9, '外界扰动（风、浪、流）', fs=9, fc=LGRAY, ec=GRAY)

    arr(ax, (16, 33), (25, 51))
    ax.text(19.2, 43.6, 'n', fontsize=9.5, color=DARK, style='italic')
    arr(ax, (16, 33), (25, 33))
    ax.text(19.8, 34.2, 'δ', fontsize=9.5, color=DARK, style='italic')
    arr(ax, (16, 33), (25, 15))
    arr(ax, (48, 52), (59, 44.3))
    arr(ax, (48, 33), (56, 33))
    arr(ax, (48, 14), (59, 21.7))
    arr(ax, (80, 33), (86, 33))
    arr(ax, (68, 12), (68, 22), color=GRAY, ls='--')

    # 运动状态反馈（虚线，顶部绕行回到模块）
    seg(ax, [(92.5, 39.2), (92.5, 60), (36, 60), (36, 59.4)], color=MID, lw=1.4, ls='--')
    arr(ax, (36, 59.6), (36, 58.3), color=MID, lw=1.4, ls='--', ms=12)
    ax.text(64, 61.1, '状态反馈 u, v, r', fontsize=8.5, color=MID,
            ha='center', style='italic')
    save(fig, 'fig01_mmg_structure.png')


# ---------------------------------------------------------------- fig02
def fig02():
    W, H = 100, 76
    fig, ax = new_canvas(W, H)
    ax.set_aspect('equal')
    title(ax, W, H, 'MMG 坐标系与运动变量', dy=2.4)

    def rot(pts, deg):
        a = np.deg2rad(deg)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        return np.dot(np.asarray(pts, float), R.T)

    th = 20.0            # 船艏向（相对 x0）
    G = np.array([56.0, 40.0])

    # 地球固定系
    arr(ax, (13, 15), (41, 15), color=GRAY, lw=1.5)
    arr(ax, (13, 15), (13, 37), color=GRAY, lw=1.5)
    ax.text(43, 14.4, '$x_0$', fontsize=11, color=GRAY)
    ax.text(10.4, 38.5, '$y_0$', fontsize=11, color=GRAY)
    ax.text(11.6, 12.8, 'O', fontsize=11, color=GRAY, ha='right')
    ax.text(13, 7.5, '地球固定系 O-$x_0 y_0$', fontsize=10, color=GRAY, ha='left')

    # 船体多边形（船艏指向 +x 局部方向）
    hull_local = [(15, 0), (8, 3.4), (-10, 3.4), (-13.5, 1.8),
                  (-13.5, -1.8), (-10, -3.4), (8, -3.4)]
    hull = rot(hull_local, th) + G
    ax.add_patch(Polygon(hull, closed=True, fc=LIGHT, ec=MAIN, lw=1.8, zorder=3))
    ax.plot(*G, 'o', ms=4, color=MAIN, zorder=5)
    ax.text(G[0] - 2.4, G[1] - 2.2, 'G', fontsize=10, color=DARK)
    ax.text(74, 54, '随船系 G-xy', fontsize=10, color=GRAY, ha='center')

    # 船体系 x / y 轴
    xd = np.array([np.cos(np.deg2rad(th)), np.sin(np.deg2rad(th))])
    yd = np.array([np.cos(np.deg2rad(th - 90)), np.sin(np.deg2rad(th - 90))])
    arr(ax, G, G + 24 * xd, color=MAIN, lw=1.8)
    ax.text(*(G + 26.2 * xd), 'x', fontsize=11, color=MAIN)
    arr(ax, G, G + 13 * yd, color=MAIN, lw=1.8)
    ax.text(*(G + 15.5 * yd + np.array([0.8, -0.6])), 'y（右舷）', fontsize=9.5, color=MAIN)

    # 航速 U 及分解 u / v，漂角 β
    beta = 12.0
    ua = th - beta
    ud = np.array([np.cos(np.deg2rad(ua)), np.sin(np.deg2rad(ua))])
    T = G + 20 * ud
    arr(ax, G, T, color=DARK, lw=2.0)
    ax.text(*(T + np.array([1.1, -1.2])), 'U', fontsize=11, color=DARK, fontweight='bold')
    d = float(np.dot(T - G, xd))
    F = G + d * xd
    seg(ax, [F, T], color=GRAY, lw=1.3, ls='--')
    ax.text(72.3, 45.0, 'u', fontsize=10, color=DARK, style='italic')
    ax.text(*((F + T) / 2 + np.array([1.2, 0.2])), 'v', fontsize=10, color=DARK, style='italic')
    p1 = G + 11 * ud
    p2 = G + 11 * xd
    arr(ax, p1, p2, color=GRAY, lw=1.2, rad=-0.3, ms=9)
    ax.text(71.3, 43.3, 'β（漂角）', fontsize=9, color=GRAY, ha='center')

    # 航向角 ψ（x0 参考虚线 + 圆弧）
    seg(ax, [G, G + np.array([36, 0])], color=GRAY, lw=1.2, ls='--')
    arr(ax, G + 30 * np.array([1, 0]), G + 30 * xd, color=GRAY, lw=1.3, rad=-0.25, ms=10)
    ax.text(*(G + 34 * np.array([np.cos(np.deg2rad(th / 2)),
                                 np.sin(np.deg2rad(th / 2))]) + np.array([0.4, 0.6])),
            'ψ', fontsize=12, color=GRAY)

    # 舵角 δ
    stern = G + rot([[-15, 0]], th)[0]
    rud_local = [(-0.8, -4), (0.8, -4), (0.8, 4), (-0.8, 4)]
    rud = rot(rud_local, th + 25 - 90) + stern
    ax.add_patch(Polygon(rud, closed=True, fc=MID, ec=DARK, lw=1.3, zorder=4))
    ax.annotate('舵角 δ', xy=stern + np.array([-1.5, 1.0]), xytext=(30, 24),
                fontsize=10, color=DARK,
                arrowprops=dict(arrowstyle='->', color=DARK, lw=1.2))

    # 艏摇角速度 r（顶部弧形箭头）
    r1 = G + 22 * np.array([np.cos(np.deg2rad(55)), np.sin(np.deg2rad(55))])
    r2 = G + 22 * np.array([np.cos(np.deg2rad(115)), np.sin(np.deg2rad(115))])
    arr(ax, r1, r2, color=MAIN, lw=1.6, rad=-0.3, ms=13)
    ax.text(50, 64.5, '艏摇角速度 r', fontsize=10, color=MAIN, ha='center')
    save(fig, 'fig02_mmg_coords.png')


# ---------------------------------------------------------------- fig03
def fig03():
    W, H = 100, 68
    fig, ax = new_canvas(W, H)
    title(ax, W, H, '船舶操纵仿真可视化技术分类')

    box(ax, 3, 29, 17, 12, '船舶操纵\n仿真可视化', fs=10,
        fc=MAIN, ec=MAIN, color='white', bold=True)

    centers = [56, 40, 24, 8]
    titles = ['时域数据图', '三维视景', 'Web 与数字孪生', '实时与人在环']
    items = [
        '时序曲线（舵角 / 航向 / 航速）\n航迹图（平面位置）\n极坐标旋回图\n相图（状态空间轨迹）',
        'Unity / Unreal Engine\nOSG（OpenSceneGraph）\nVega Prime\n三维航迹与姿态渲染',
        'Three.js 三维 Web 端\nCesium 地理信息可视化\n监控大屏 / 数据看板\n远程状态监视',
        'HIL 硬件在环\n操舵模拟器\nVR 沉浸式交互\n实时数据驱动',
    ]
    # 树干
    seg(ax, [(20, 35), (25, 35)], color=GRAY, lw=1.5)
    seg(ax, [(25, centers[-1]), (25, centers[0])], color=GRAY, lw=1.5)
    for c, t, it in zip(centers, titles, items):
        seg(ax, [(25, c), (31, c)], color=GRAY, lw=1.5)
        box(ax, 31, c - 4, 20, 8, t, fs=9.5, bold=True)
        seg(ax, [(51, c), (56, c)], color=GRAY, lw=1.5)
        box(ax, 56, c - 6.5, 42, 13, it, fs=8.8, fc='white', ec='#b9c4d0',
            lw=1.2, ha='left', ls=1.75)
    save(fig, 'fig03_vis_taxonomy.png')


# ---------------------------------------------------------------- fig04
def fig04():
    W, H = 100, 62
    fig, ax = new_canvas(W, H)
    title(ax, W, H, '仿真可视化流水线架构')

    box(ax, 3, 30, 19, 15, '仿真内核\nC 语言 / MMG 模型\n50 Hz 实时解算', fs=9)
    box(ax, 39, 30, 22, 15, '数据层\nCSV 文件 · WebSocket\n时序数据库', fs=9)
    box(ax, 75, 44, 24, 11, '2D 曲线终端\nmatplotlib / plotly', fs=8.5)
    box(ax, 75, 27, 24, 11, '3D 视景终端\nUnity / Three.js', fs=8.5)
    box(ax, 75, 10, 24, 11, 'Web 数字孪生\n监控大屏', fs=8.5)
    box(ax, 39, 4, 22, 11, '离线分析\nGIF 动画 / PDF 报告', fs=8.5, fc=LGRAY, ec=GRAY)

    arr(ax, (22, 37.5), (39, 37.5))
    ax.text(30.5, 39.3, '状态量输出', fontsize=8.5, color=GRAY, ha='center')
    arr(ax, (61, 42), (75, 49))
    arr(ax, (61, 36), (75, 32.5))
    arr(ax, (61, 31), (75, 16.5))
    arr(ax, (50, 29.6), (50, 15.4), color=GRAY)
    ax.text(52, 21.6, '数据记录 / 回放', fontsize=8, color=GRAY, ha='left')
    save(fig, 'fig04_vis_pipeline.png')


# ---------------------------------------------------------------- fig05
def fig05():
    W, H = 100, 68
    fig, ax = new_canvas(W, H)
    title(ax, W, H, '水动力参数辨识通用流程')

    b1 = (2, 46, 13, 12, '试验 / 实航\n数据采集', 8.5)
    b2 = (18, 46, 13, 12, '预处理\n去噪 · 同步 · 滤波', 8.5)
    b3 = (34, 46, 14, 12, '激励充分性检查\nPE / 共线性 VIF', 8)
    b4 = (51, 46, 13, 12, '辨识算法', 9.5)
    b5 = (67, 46, 13, 12, '水动力导数\nX_u, Y_v, N_r …', 8)
    b6 = (83, 46, 15, 12, '模型重构验证\nZ 形 / 旋回指标对比', 8)
    for x, y, w, h, t, fs in (b1, b2, b3, b4, b5, b6):
        box(ax, x, y, w, h, t, fs=fs)
    arr(ax, (15, 52), (18, 52))
    arr(ax, (31, 52), (34, 52))
    arr(ax, (48, 52), (51, 52))
    arr(ax, (64, 52), (67, 52))
    arr(ax, (80, 52), (83, 52))

    # 候选算法芯片
    chips = ['最小二乘 LS', '递推最小二乘 RLS', 'EKF / UKF', 'LS-SVM', '智能优化\n(CMA-ES 等)']
    cw, gap, x0 = 11.2, 2.0, 26.0
    ccs = [x0 + i * (cw + gap) + cw / 2 for i in range(5)]
    for i, (cc, t) in enumerate(zip(ccs, chips)):
        box(ax, x0 + i * (cw + gap), 28, cw, 8, t, fs=7.8, fc=LGRAY, ec=MID, lw=1.1)
    seg(ax, [(57.5, 45.6), (57.5, 40)], color=GRAY, lw=1.3)
    seg(ax, [(ccs[0], 40), (ccs[-1], 40)], color=GRAY, lw=1.3)
    for cc in ccs:
        arr(ax, (cc, 40), (cc, 36.4), color=GRAY, lw=1.2, ms=9)
    ax.text(20, 40.9, '候选算法：', fontsize=8.5, color=GRAY, ha='left')

    # 虚线反馈环：验证 → 补充试验设计
    seg(ax, [(90.5, 45.6), (90.5, 14), (8.5, 14), (8.5, 42)], color=MAIN, lw=1.4, ls='--')
    arr(ax, (8.5, 42), (8.5, 45.6), color=MAIN, lw=1.4, ls='--', ms=13)
    ax.text(49, 16.4, '验证不满足精度要求 → 补充试验设计', fontsize=9,
            color=MAIN, ha='center')
    save(fig, 'fig05_ident_flow.png')


# ---------------------------------------------------------------- fig06
def fig06():
    methods = ['最小二乘系', '卡尔曼滤波系', '机器学习系', '智能优化系']
    dims = ['预报精度', '在线能力', '数据需求低（反向）', '工程成熟度']
    scores = np.array([
        [4, 4, 5, 4],   # 预报精度
        [4, 5, 2, 1],   # 在线能力
        [4, 3, 1, 2],   # 数据需求低（反向：需求越低柱越高）
        [5, 4, 2, 3],   # 工程成熟度
    ], dtype=float)
    colors = [MAIN, MID, '#8e9aaf', '#c7d3e0']

    fig, ax = plt.subplots(figsize=(WPX / DPI, 6.4), dpi=DPI)
    fig.subplots_adjust(left=0.07, right=0.98, top=0.80, bottom=0.16)
    n_g, n_s = len(methods), len(dims)
    width = 0.19
    x = np.arange(n_g)
    for i in range(n_s):
        bars = ax.bar(x + (i - (n_s - 1) / 2) * width, scores[i], width,
                      label=dims[i], color=colors[i], edgecolor='white', lw=0.6)
        for b in bars:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.08,
                    f'{int(b.get_height())}', ha='center', va='bottom',
                    fontsize=8.5, color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels(methods, fontsize=11)
    ax.set_ylabel('定性评分（1–5 分）', fontsize=10.5)
    ax.set_ylim(0, 5.9)
    ax.set_yticks(range(0, 6))
    ax.grid(axis='y', color='#d9dee5', lw=0.8, zorder=0)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.suptitle('辨识方法多维定性评分对比', fontsize=14, fontweight='bold',
                 color=DARK, y=0.975)
    fig.text(0.5, 0.895, '结论：岭回归 / CLS（最小二乘系）是精度–效率折中最优，工程应用首选',
             ha='center', fontsize=11, color=GRAY)
    ax.legend(ncol=4, loc='upper center', bbox_to_anchor=(0.5, -0.09),
              fontsize=9.5, frameon=False)
    save(fig, 'fig06_methods_compare.png')


# ---------------------------------------------------------------- fig07
def fig07():
    W, H = 100, 64
    fig, ax = new_canvas(W, H)
    title(ax, W, H, '物理–数据混合建模架构（MMG + 神经网络残差补偿）')

    box(ax, 2, 36, 15, 14, '输入\nu, v, r\nδ, n', fs=9, fc=LGRAY, ec=GRAY)
    box(ax, 26, 36, 26, 14, 'MMG 物理骨架（主链路）\nX_phys, Y_phys, N_phys', fs=8.5)
    box(ax, 74, 36, 22, 14, '输出\nX, Y, N 力 / 力矩预测', fs=8.5,
        fc=MAIN, ec=MAIN, color='white', bold=True)

    # 求和点
    ax.add_patch(Circle((62, 43), 3.2, fc='white', ec=MAIN, lw=1.8, zorder=3))
    ax.text(62, 43, 'Σ', fontsize=13, ha='center', va='center', color=DARK, zorder=4)

    # 数据驱动支路
    box(ax, 20, 10, 20, 12, 'OOD 检测\n分布外样本拦截', fs=8.5, fc=LGRAY, ec=GRAY)
    box(ax, 48, 10, 26, 12, '神经网络残差补偿\nΔX, ΔY, ΔN', fs=9, fc='#e8eef7')
    box(ax, 52, 26, 18, 7, '±20% 物理输出约束', fs=8, fc='white', ec=MID, lw=1.2)
    box(ax, 77, 10, 21, 12, '结论\n预测精度提升 30~50%', fs=9,
        fc='#e4eef9', ec=MAIN, bold=True)

    seg(ax, [(9.5, 35.6), (9.5, 16)], color=GRAY, lw=1.4)
    arr(ax, (9.5, 16), (19.6, 16), color=GRAY, lw=1.4)
    ax.text(30, 23.6, '数据驱动残差支路（并联）', fontsize=8, color=GRAY, ha='center')
    arr(ax, (40, 16), (48, 16), color=GRAY, lw=1.4)
    arr(ax, (61, 22), (61, 26), color=GRAY, lw=1.4)
    arr(ax, (61, 33), (61, 39.6), color=GRAY, lw=1.4)
    ax.text(61, 7.2, '千级样本训练', fontsize=8, color=GRAY, ha='center', style='italic')

    arr(ax, (17, 43), (26, 43))
    arr(ax, (52, 43), (58.6, 43))
    arr(ax, (65.4, 43), (74, 43))
    save(fig, 'fig07_hybrid_model.png')


# ---------------------------------------------------------------- fig08
def fig08():
    W, H = 100, 74
    fig, ax = new_canvas(W, H)
    title(ax, W, H, '模型精度优化路线总览')

    box(ax, 35, 56, 30, 11, '数据获取\n拘束试验 · CFD 虚拟 PMM · 实船数据', fs=8.5)
    box(ax, 72, 32.5, 26, 11, '参数辨识\nCLS · RLS · EKF · LS-SVM · CMA-ES', fs=8)
    box(ax, 35, 9, 30, 11, '结构改进\n4DOF 扩展 · 浅水 · 风浪流 · 混合建模', fs=8.5)
    box(ax, 2, 32.5, 26, 11, '验证基准\nSIMMAN 对标 · 不确定度量化', fs=8.5)

    ax.add_patch(Circle((50, 38), 10, fc=MAIN, ec=DARK, lw=2, zorder=3))
    ax.text(50, 38, '精度持续提升\n闭 环', fontsize=10.5, ha='center', va='center',
            color='white', fontweight='bold', linespacing=1.6, zorder=4)

    arr(ax, (65, 61.5), (85, 44), rad=0.3, lw=1.8, ms=17)
    arr(ax, (85, 32), (65, 14.5), rad=0.3, lw=1.8, ms=17)
    arr(ax, (35, 14.5), (15, 32), rad=0.3, lw=1.8, ms=17)
    arr(ax, (15, 44), (35, 61.5), rad=0.3, lw=1.8, ms=17)

    ax.text(15, 28, 'SIMMAN2020 误差量级：\nZ 形试验 ~16% · 旋回试验 ~7%',
            fontsize=8, color=GRAY, ha='center', va='top', linespacing=1.6)
    save(fig, 'fig08_accuracy_roadmap.png')


# ---------------------------------------------------------------- fig12
def _tag_box(ax, x, y, w, h, tag, content, fs=8.2, fc=LGRAY, ec=MAIN, lw=1.4):
    """带左上角类别标签的内容框（fig12 专用）。"""
    ax.add_patch(FancyBboxPatch((x, y), w, h,
                                boxstyle='round,pad=0,rounding_size=0.9',
                                fc=fc, ec=ec, lw=lw, zorder=2))
    ax.text(x + 2.2, y + h - 2.0, tag, ha='left', va='top',
            fontsize=8.0, fontweight='bold', color=MAIN, zorder=3)
    ax.text(x + w / 2, y + (h - 3.0) / 2, content, ha='center', va='center',
            fontsize=fs, color=INK, linespacing=1.55, zorder=3)


def fig12():
    W, H = 168, 100
    fig, ax = new_canvas(W, H)
    title(ax, W, H, 'MMG 升级三阶段实施路线图', dy=2.4)

    cols = [
        (2,  '阶段一（近期）\nMMG 内核替换',
         '3-DOF MMG 替换 Nomoto 被控对象\n场景 / 可视化 / Web 链路复用',
         '新增 control/sim/mmg_plant.h\n（mmg_plant_t / mmg_plant_step）\n'
         'KVLCC2 公开参数集落地\nar_sim 增 --plant nomoto|mmg 开关\n'
         'CSV 增补 u/v/x/y/nps 状态列\nshipmmg / pymaneuvering 交叉验证',
         'ctest 全绿；35° 旋回与\n10°/10°、20°/20° Z 形对标\n误差 ≤15%；单拍 ≤4×Nomoto',
         '约 20 人日\n（含验证环境搭建）'),
        (59, '阶段二（中期）\n参数获取与在线辨识',
         '参数标定—微调链闭环\n经验公式 / CFD 取初值\n+ 在线辨识导数子集',
         '经验公式估算器 + CFD 虚拟 PMM\n（线性导数误差 <10% 量级）\n'
         'RLS 链扩展：(K,T) → MMG 导数子集\n激励门 / 物理门限 / 自降频复用\n'
         'VIF 共线性诊断 + 不确定度报告\n激励升级：大角 Z 形 + 旋回 + PRBS',
         '在线辨识线性导数收敛误差 ≤10%\n闭环指标沿用 §1.5 / §10.2\n判据体系全 PASS',
         '约 30 人日\n（CFD 算力另计）'),
        (116, '阶段三（远期·可选演进）\n灰箱混合与可视化升级',
         'MMG + NN 灰箱混合模型\nWeb 三维 / 数字孪生可视化',
         '力/力矩级 NN 残差补偿\n+ 20% 输出约束\nkNN 距离 OOD 检测\n'
         'Three.js 3D 姿态 + Plotly.js\n时序 + WebSocket 推送\nHIL 实时部署评估',
         '较纯 MMG 精度提升 30~50%\n（文献量级复现）\nOOD 检出有效、无误伤',
         '立项后评估\n（数据积累为前提）'),
    ]
    CW = 50
    for x0, head, goal, tasks, gate, cost in cols:
        box(ax, x0, 88, CW, 8, head, fs=10.5, fc=MAIN, ec=DARK,
            lw=1.6, color='white', bold=True)
        _tag_box(ax, x0, 74, CW, 12, '【目标】', goal, fs=8.2, fc=LIGHT)
        _tag_box(ax, x0, 34, CW, 38, '【关键任务】', tasks, fs=8.0, fc=LGRAY)
        _tag_box(ax, x0, 18, CW, 14, '【验收门】', gate, fs=8.0, fc='white', lw=2.0)
        _tag_box(ax, x0, 6, CW, 10, '【工作量】', cost, fs=8.2, fc=LIGHT)

    arr(ax, (52.5, 53), (58.5, 53), lw=2.2, ms=18)
    arr(ax, (109.5, 53), (115.5, 53), lw=2.2, ms=18)

    seg(ax, [(141, 6), (141, 2.8), (27, 2.8)], color=GRAY, lw=1.6, ls='--')
    arr(ax, (27, 2.8), (27, 5.4), color=GRAY, lw=1.6, ls='--', ms=14)
    ax.text(84, 4.0, '验证数据回注 · 辨识结果反馈 · 模型迭代修正',
            fontsize=8.5, color=GRAY, ha='center', va='center', style='italic')
    save(fig, 'fig12_impl_roadmap.png')


if __name__ == '__main__':
    fig01()
    fig02()
    fig03()
    fig04()
    fig05()
    fig06()
    fig07()
    fig08()
    fig12()
    print('all done')
