#!/usr/bin/env python3
"""Generate editable, schematic figures for the MMG + FNN implementation guide."""
from pathlib import Path
import re
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Polygon, Circle
import numpy as np

OUT = Path(__file__).resolve().parent / 'figures'
OUT.mkdir(parents=True, exist_ok=True)
NAVY, TEAL, ORANGE, INK = '#12324a', '#148a84', '#dc792d', '#18394a'
PALE, WARM, GREY = '#eaf4f3', '#fff2e5', '#edf2f5'
plt.rcParams.update({'font.family': 'Noto Sans CJK SC', 'font.size': 12,
                     'svg.fonttype': 'path', 'figure.facecolor': 'white',
                     'savefig.facecolor': 'white'})

def canvas(title, subtitle=''):
    title = re.sub(r'^\d+\s+', '', title)
    fig, ax = plt.subplots(figsize=(10, 5.2))
    fig.subplots_adjust(left=.025, right=.975, bottom=.06, top=.87)
    ax.set_xlim(0, 10); ax.set_ylim(0, 4.4); ax.axis('off')
    fig.text(.035, .955, title, fontsize=16, weight='bold', color=NAVY, va='top')
    if subtitle: fig.text(.035, .905, subtitle, fontsize=11, color=INK, va='top')
    return fig, ax

def box(ax, x, y, w, h, text, color=NAVY, fill=GREY, fs=12):
    p = FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.04,rounding_size=0.11',
                       linewidth=1.5, edgecolor=color, facecolor=fill)
    ax.add_patch(p)
    ax.text(x+w/2, y+h/2, text, ha='center', va='center', fontsize=fs, color=color,
            linespacing=1.35)

def arrow(ax, a, b, color=NAVY, style='-|>', lw=1.7):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=13,
                                 linewidth=lw, color=color))

def note(ax, x, y, text, **kw):
    ax.text(x, y, text, fontsize=11, color=kw.pop('color', INK), va='center', **kw)

def save(fig, name):
    # Check all visible text bounds before saving. Matplotlib reports display pixels.
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    bounds = fig.bbox
    for t in fig.findobj(match=matplotlib.text.Text):
        if t.get_visible() and t.get_text():
            b = t.get_window_extent(renderer=renderer)
            if b.x0 < -1 or b.y0 < -1 or b.x1 > bounds.x1+1 or b.y1 > bounds.y1+1:
                raise RuntimeError(f'{name}: text outside figure: {t.get_text()!r} {b}')
    fig.savefig(OUT / (name + '.svg'))
    fig.savefig(OUT / (name + '.png'), dpi=180)
    plt.close(fig)

# 01 architecture
fig, ax = canvas('01  MMG + FNN 预测架构', '候选方案示意：预测与影子运行；各约束需目标船验证')
box(ax,.1,1.65,1.45,1.0,'状态与\n执行器反馈')
box(ax,2.15,2.75,1.45,.8,'MMG 物理力',TEAL,PALE)
box(ax,2.15,.65,1.45,.8,'FNN 残差',ORANGE,WARM)
box(ax,4.25,.65,1.55,.8,'限幅 +\nOOD 门控',ORANGE,WARM)
box(ax,6.3,1.65,1.25,.9,'力与力矩\n相加')
box(ax,8.1,1.65,1.65,.9,'质量阵求解\n与数值积分',TEAL,PALE)
for a,b in [((1.55,2.35),(2.15,3.15)),((1.55,1.85),(2.15,1.05)),((3.6,1.05),(4.25,1.05)),((3.6,3.15),(6.3,2.35)),((5.8,1.05),(6.3,1.85)),((7.55,2.1),(8.1,2.1))]: arrow(ax,a,b)
note(ax,.25,.18,'输入质量检查、模型有效域与异常状态贯穿全链路')
save(fig,'01_architecture')

# 02 frames
fig, ax = canvas('02  船体系、速度与传感器杆臂', '平面示意；箭头和距离不代表真实尺度')
boat=Polygon([(4.7,3.75),(5.45,3.05),(5.45,1.0),(5.1,.65),(4.3,.65),(3.95,1.0),(3.95,3.05)],
             closed=True,facecolor=PALE,edgecolor=NAVY,linewidth=2); ax.add_patch(boat)
ax.add_patch(Circle((4.7,2.1),.055,color=NAVY)); note(ax,4.84,2.08,'CG')
ax.add_patch(Circle((4.35,3.05),.055,color=ORANGE)); note(ax,2.55,3.45,'传感器安装点',color=ORANGE)
arrow(ax,(3.75,3.38),(4.3,3.08),ORANGE); arrow(ax,(4.7,2.1),(4.35,3.05),ORANGE, '<->')
note(ax,2.35,2.58,'杆臂：CG → 传感器')
arrow(ax,(4.7,2.1),(4.7,3.55),NAVY); note(ax,4.83,3.67,'x：前')
arrow(ax,(4.7,2.1),(6.55,2.1),NAVY); note(ax,6.6,2.1,'y：右')
arrow(ax,(7.0,1.5),(7.0,2.9),TEAL); note(ax,6.25,3.25,'水相对速度 u',color=TEAL)
arrow(ax,(8.65,1.5),(8.65,2.9),ORANGE); note(ax,7.4,.95,'对地速度：含流速影响',color=ORANGE)
save(fig,'02_frames')

# 03 pipeline
fig, ax = canvas('03  数据处理与防泄漏', '先按整航次划分，再生成窗口；训练统计量不得使用测试集')
box(ax,.15,2.65,1.65,.8,'原始传感器\n执行器数据')
box(ax,2.1,2.65,1.7,.8,'时钟同步\n坐标与杆臂标定',TEAL,PALE)
box(ax,4.15,2.65,1.6,.8,'按整航次\n划分数据')
for x,y,text,col in [(6.45,3.45,'Train\n拟合模型',TEAL),(6.45,2.45,'Validation\n选择超参',NAVY),(8.35,3.45,'Calibration\n校准 OOD',ORANGE),(8.35,2.45,'Test\n封存测试',NAVY)]:
    box(ax,x,y,1.45,.75,text,col,PALE if col==TEAL else WARM if col==ORANGE else GREY,11)
arrow(ax,(1.8,3.05),(2.1,3.05));arrow(ax,(3.8,3.05),(4.15,3.05))
ax.plot([5.75,6.08,6.08],[3.05,3.05,4.30],color=NAVY,lw=1.4)
ax.plot([6.08,6.08],[3.05,2.15],color=NAVY,lw=1.4)
ax.plot([6.08,9.075],[4.30,4.30],color=NAVY,lw=1.4)
ax.plot([6.08,9.075],[2.15,2.15],color=NAVY,lw=1.4)
for x in [7.175,9.075]:
    arrow(ax,(x,4.30),(x,4.20)); arrow(ax,(x,2.15),(x,2.45))
box(ax,.45,.65,9.05,.8,'训练集拟合归一化与 MMG → 验证集选型 → 校准集定门控 → 测试集最终评估',TEAL,PALE,11)
save(fig,'03_data_pipeline')

# 04 rollout
fig, ax = canvas('04  多步滚动预测时间尺度', '以下均为候选设置，尚未验证；精度和耗时须在目标硬件与航次上评估')
box(ax,.15,2.8,2.25,.9,'积分子步 h_int\n10 ms',TEAL,PALE)
box(ax,2.85,2.8,2.25,.9,'预测输出间隔\n50 ms',ORANGE,WARM)
box(ax,5.55,2.8,3.8,.9,'训练窗口 T = 40 步\n40 × 50 ms = 2 s',NAVY,GREY)
arrow(ax,(2.4,3.25),(2.85,3.25)); arrow(ax,(5.1,3.25),(5.55,3.25))
ax.plot([.75,9.25],[1.45,1.45],color=NAVY,lw=2)
for i in range(41):
    x=.75+i*8.5/40
    ax.plot([x,x],[1.38,1.52 if i%10 else 1.65],color=TEAL,lw=1.4)
for i,lab in [(0,'0 s'),(10,'0.5 s'),(20,'1.0 s'),(30,'1.5 s'),(40,'2.0 s')]:
    ax.text(.75+i*8.5/40,.98,lab,ha='center',fontsize=11,color=INK)
note(ax,2.05,.4,'每个 50 ms 输出间隔包含 5 个 10 ms 积分子步')
save(fig,'04_rollout')

# 05 OOD: schematic distribution and gating function, no performance claims.
fig, ax = canvas('05  OOD 距离门控示意', '合成点与示意函数；非实测数据，也不代表检测性能')
rng=np.random.default_rng(57)
pts=rng.multivariate_normal([2.2,2.25],[[.32,.08],[.08,.27]],size=90)
ax.scatter(pts[:,0],pts[:,1],s=17,color=TEAL,alpha=.65)
ax.scatter([4.2],[3.4],marker='x',s=110,color=ORANGE,linewidths=2.5)
ax.plot([2.2,4.2],[2.25,3.4],color=ORANGE,ls='--',lw=1.4)
note(ax,.8,3.9,'训练特征点（示意）');note(ax,3.8,3.75,'外点',color=ORANGE)
note(ax,1.4,.45,'二维投影仅用于展示')
ax.plot([5.65,5.65,9.3],[.9,3.45,3.45],alpha=0) # fixed schematic region
ax.plot([5.85,5.85],[1.0,3.4],color=NAVY);ax.plot([5.85,9.35],[1.0,1.0],color=NAVY)
q=np.linspace(0.0, 1.0, 100)
ax.plot([5.85,7.0],[3.05,3.05],lw=2.5,color=TEAL)
ax.plot(7.0+1.2*q, 1.35+1.7*(1-3*q*q+2*q*q*q), lw=2.5,color=TEAL)
ax.plot([8.2,9.2],[1.35,1.35],lw=2.5,color=TEAL)
for x, label in [(7.0, 'd_in'), (8.2, 'd_out')]:
    ax.plot([x,x],[.96,1.08],color=NAVY,lw=1.2)
    ax.text(x,.78,label,ha='center',fontsize=11,color=INK)
ax.text(5.42,3.05,'1',fontsize=11);ax.text(5.42,1.35,'0',fontsize=11)
note(ax,7.05,3.72,'门控系数 α');note(ax,7.65,.35,'距离增大 →')
ax.text(7.2,2.35,'过渡区',fontsize=11,color=ORANGE,rotation=-25)
save(fig,'05_ood')

# 06 timing
fig, ax = canvas('06  多速率任务释放时序', '相位仅为示意；完成和发布时刻取决于实际耗时')
left,right=2.4,9.45
for y,label in [(3.35,'100 Hz 基时'),(2.3,'50 Hz 控制'),(1.25,'20 Hz 预测任务释放')]:
    note(ax,.15,y,label); ax.plot([left,right],[y,y],color=NAVY,lw=1.3)
for t in range(0,101,10):
    x=left+(right-left)*t/100
    ax.plot([x,x],[3.23,3.47],color=TEAL,lw=2)
    if t%20==0: ax.plot([x,x],[2.16,2.44],color=NAVY,lw=2)
    if t%50==0: ax.scatter([x],[1.25],marker='D',color=ORANGE,s=45,zorder=3)
    ax.text(x,.68,str(t),ha='center',fontsize=11,color=INK)
note(ax,8.85,.25,'时间 ms')
save(fig,'06_timing')

# 07 modules
fig, ax = canvas('07  模块与控制边界', '模型包经版本和一致性验证；预测数据用于只读记录')
box(ax,.2,3.1,1.65,.75,'离线训练',TEAL,PALE)
box(ax,2.3,3.1,1.65,.75,'模型包\n权重与归一化')
box(ax,4.4,3.1,1.65,.75,'C 纯推理',ORANGE,WARM)
box(ax,6.5,3.1,1.45,.75,'纯 RHS',TEAL,PALE)
box(ax,8.35,3.1,1.4,.75,'预测任务')
for x in [1.85,3.95,6.05,7.95]: arrow(ax,(x,3.475),(x+.45,3.475))
box(ax,6.45,1.35,3.3,.8,'只读日志 / 影子评估',TEAL,PALE)
arrow(ax,(9.05,3.1),(8.1,2.15),TEAL)
box(ax,.25,1.35,4.7,.8,'50 Hz 控制任务边界',NAVY,GREY)
note(ax,.48,.62,'独立调度与数据接口；控制链不依赖预测输出')
save(fig,'07_modules')

# 08 validation
fig, ax = canvas('08  验证与进入下一阶段的门槛', '全部阶段为待完成工作；通过标准需提前确定')
items=[('接口契约','单位 / 时间 / 坐标'),('数值验证','积分 / 故障注入'),('实现一致','训练端 / C 端'),
       ('独立航次','分层比较基线'),('SIL / HIL','实时与故障'),('影子运行','独立评估')]
for i,(a,b) in enumerate(items):
    x=.12+i*1.65
    box(ax,x,2.1,1.42,1.2,a+'\n'+b,TEAL if i<3 else NAVY,PALE if i<3 else GREY,11)
    ax.text(x+.71,1.7,'待完成',ha='center',fontsize=11,color=ORANGE)
    if i<5: arrow(ax,(x+1.42,2.7),(x+1.64,2.7))
note(ax,.35,.8,'发现未通过项 → 修正并重新验证；影子阶段先记录预测，不直接控制')
save(fig,'08_validation')
print(f'Generated 8 SVG + 8 PNG in {OUT}')
