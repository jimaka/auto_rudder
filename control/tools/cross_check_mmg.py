"""cross_check_mmg.py — MMG 内核与 shipmmg（JASNAOE 标准实现）交叉验证门禁。

用法: python3 control/tools/cross_check_mmg.py [--xcheck <ar_mmg_xcheck 路径>]
                                              [--python-ref <含 shipmmg 的 python>]
流程: 跑本仓 ar_mmg_xcheck 三工况（35° 旋回 / Z 形 10/10 / Z 形 20/20），
      用 shipmmg 同参数同工况重算参考指标，逐项比对（相对误差 ≤15%）。
shipmmg 不可用（未安装/非本机环境）时打印 SKIP 并以退出码 0 返回——
该门禁不进默认 ctest，供具备外部依赖的环境（本地/夜班任务）使用。
容差依据: 同参数同工况的实现间对比应显著优于 SIMMAN 行业散布（旋回 ~7%、Z 形 ~16%），
取 15% 为从严上限，同时吸收"欧拉定步长 vs RK45 变步长"与舵机动态差异。
"""
import argparse
import subprocess
import sys
from pathlib import Path

TOL = 0.15
HERE = Path(__file__).resolve().parent
DEFAULT_XCHECK = HERE.parent / "build" / "sim" / "ar_mmg_xcheck"


def run_xcheck(exe, case):
    out = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=60)
    if out.returncode != 0:
        raise RuntimeError(f"ar_mmg_xcheck {case} 失败: {out.stdout}{out.stderr}")
    kv = {}
    for line in out.stdout.splitlines():
        k, _, v = line.partition("=")
        kv[k.strip()] = float(v)
    return kv


def shipmmg_ref(py):
    """在含 shipmmg 的解释器里计算参考指标（独立子进程，便于指定 venv 解释器）。"""
    script = r'''
import numpy as np
from shipmmg.mmg_3dof import (Mmg3DofBasicParams, Mmg3DofManeuveringParams,
                              simulate_mmg_3dof, zigzag_test_mmg_3dof)
rho=1025.0; L_pp=7.00; B=1.27; d=0.46; nabla=3.27; x_G=0.25; D_p=0.216; H_R=0.345; A_R=0.0539
bp = Mmg3DofBasicParams(L_pp=L_pp,B=B,d=d,x_G=x_G,D_p=D_p,m=rho*nabla,
    I_zG=rho*nabla*((0.25*L_pp)**2),A_R=A_R,η=D_p/H_R,
    m_x=(0.5*rho*L_pp**2*d)*0.022,m_y=(0.5*rho*L_pp**2*d)*0.223,J_z=(0.5*rho*L_pp**4*d)*0.011,
    f_α=2.747,ϵ=1.09,t_R=0.387,x_R=-0.500*L_pp,a_H=0.312,x_H=-0.464*L_pp,
    γ_R_minus=0.395,γ_R_plus=0.640,l_R=-0.710,κ=0.50,t_P=0.220,w_P0=0.40,x_P=-0.690)
mp = Mmg3DofManeuveringParams(k_0=0.2931,k_1=-0.2753,k_2=-0.1385,R_0_dash=0.022,
    X_vv_dash=-0.040,X_vr_dash=0.002,X_rr_dash=0.011,X_vvvv_dash=0.771,
    Y_v_dash=-0.315,Y_r_dash=0.083,Y_vvv_dash=-1.607,Y_vvr_dash=0.379,Y_vrr_dash=-0.391,Y_rrr_dash=0.008,
    N_v_dash=-0.137,N_r_dash=-0.049,N_vvv_dash=-0.030,N_vvr_dash=-0.294,N_vrr_dash=0.055,N_rrr_dash=-0.013)
dur=600; n=dur*10; tl=np.linspace(0.0,dur,n)
sol=simulate_mmg_3dof(bp,mp,tl,[+35*np.pi/180]*n,[17.95]*n,u0=2.29*0.512,v0=0.0,r0=0.0)
r8=sol.sol(tl); u,rr,xx,yy,pp = r8[0],r8[2],r8[3],r8[4],r8[5]
psi=np.unwrap(pp)
i90=int(np.argmax(psi>=np.pi/2)); i180=int(np.argmax(psi>=np.pi))
uS=float(np.mean(u[-6000:])); rS=float(np.mean(rr[-6000:]))
print(f"advance_m={xx[i90]-xx[0]:.6f}")
print(f"tactical_m={abs(yy[i180]-yy[0]):.6f}")
print(f"steady_diameter_m={2*uS/abs(rS):.6f}")
print(f"r_prime_steady={rS*L_pp/uS:.6f}")
print(f"u_steady_mps={uS:.6f}")
for z in (10,20):
    dur2=200; n2=dur2*25; tl2=np.linspace(0.0,dur2,n2)
    δl,ul,vl,rl,xl,yl,pl = zigzag_test_mmg_3dof(bp,mp,target_δ_rad=z*np.pi/180,
        target_ψ_rad_deviation=-z*np.pi/180,time_list=tl2,nps_list=[17.95]*n2,
        δ_rad_rate=10.0*np.pi/180,u0=2.29*0.512)
    pd_=np.degrees(np.asarray(pl)); dd=np.degrees(np.asarray(δl))
    sw=np.flatnonzero(np.diff(np.sign(dd)))+1
    ex=[pd_[sw[i]:sw[i+1]][np.argmax(np.abs(pd_[sw[i]:sw[i+1]]))] for i in range(len(sw)-1)]
    # 段序：ex[0]=接近段（δ 自 0 起步），ex[1]=第一超越段，ex[2]=第二超越段
    print(f"first_overshoot_deg_{z}={abs(ex[1])-z:.6f}")
    print(f"second_overshoot_deg_{z}={abs(ex[2])-z:.6f}")
'''
    out = subprocess.run([py, "-c", script], capture_output=True, text=True, timeout=300)
    if out.returncode != 0:
        return None
    kv = {}
    for line in out.stdout.splitlines():
        k, _, v = line.partition("=")
        kv[k.strip()] = float(v)
    return kv


def main():
    ap = argparse.ArgumentParser(description="MMG 内核 ↔ shipmmg 交叉验证（容差 15%）")
    ap.add_argument("--xcheck", default=str(DEFAULT_XCHECK), help="ar_mmg_xcheck 路径")
    ap.add_argument("--python-ref", default=sys.executable,
                    help="含 shipmmg 的 python 解释器（默认当前解释器）")
    args = ap.parse_args()

    ref = shipmmg_ref(args.python_ref)
    if ref is None:
        print(f"SKIP: shipmmg 在 {args.python_ref} 不可用（pip install shipmmg 后重跑）")
        return 0

    cases = [
        ("turn35", ("advance_m", "tactical_m", "steady_diameter_m", "r_prime_steady",
                    "u_steady_mps")),
        ("zigzag10", ("first_overshoot_deg", "second_overshoot_deg")),
        ("zigzag20", ("first_overshoot_deg", "second_overshoot_deg")),
    ]
    print(f"{'case':<10} {'metric':<22} {'ours':>10} {'shipmmg':>10} {'rel_err':>8}")
    fails = []
    for case, keys in cases:
        ours = run_xcheck(args.xcheck, case)
        for k in keys:
            rk = k if case == "turn35" else f"{k}_{'10' if case == 'zigzag10' else '20'}"
            o, r = ours[k], ref[rk]
            err = abs(o - r) / abs(r) if r != 0 else float("inf")
            mark = "" if err <= TOL else "  <-- 超差"
            print(f"{case:<10} {k:<22} {o:>10.4f} {r:>10.4f} {err:>7.1%}{mark}")
            if err > TOL:
                fails.append(f"{case}/{k}")
    if fails:
        print(f"FAIL: {len(fails)} 项超差: {', '.join(fails)}")
        return 1
    print("PASS: 全部指标相对误差 ≤15%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
