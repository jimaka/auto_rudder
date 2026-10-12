# 第三轮：全项目排查新发现修复记录

承接 spec.md 与 implementation-first-three.md（第一、二轮 23 项）。本轮先以 12 路并行审查覆盖全部模块（头文件、仿真器、CLI、Python 工具、JS UI、测试质量），再按文件互斥分 12 个包并行修复。以下全部为排查新发现（不含已知 23 项）。

## 修复清单（按模块）

### nomoto_identifier.h（包A）
- N-01（P1）：RLS 协方差递推浮点反对称分量被 1/λ 指数放大，约 10.3 h 激励（第 36970 拍）后 θ/P 突变 NaN 且永不自愈——每拍对称化 P + θ/P 非有限自检 reset（探针实测修复前第 36970 拍 NaN，修复后 10 万拍对称有界）。
- N-03（P3）：参数入口无校验——新增 `nomoto_identifier_validate_params_()` 与 `nomoto_identifier_try_set_params()`（非法拒绝保原值），`init_params` 非法回退默认。
- 测试：`InvalidWhenOutOfRange` 补 7 条拒绝分支断言；新增 `SetParamsAcceptsValidRejectsInvalid`、`LongRunCovarianceStaysSymmetricFinite`（10 万拍长跑）。

### autopilot_core.h（包B）
- N1（P1）：故障恢复拍舵速限幅基准由"上一舵令"改为实际舵角（修复前偏差可达 55°）——`FaultRecoveryRateLimitsFromActualRudder` 钉住。
- `InvalidReferenceAndPeriodDoNotAdvanceControl`：dt=0.005 分支精确断言 `AP_CONTROL_PD_ERROR`。
- 包J 追加：恢复路径 `auto_tuner_suspend` → `auto_tuner_suspend_recovery`（保留振荡证据）；`FaultRecoveryPreservesOscillationEvidence`、`UnsafeOscillationRevertsToBaselineAndFreezesEsc`（重写原 HoldsLastCommand）。

### maneuver_sequencer.h（包C）
- N-02（P3）：五个预置机动工厂补参数校验（非法返回 0）；`set_legs(NULL, n>0)` 空指针修复。
- 测试：`RateTriggerAdvances`（RATE 触发器首测）、`LegsAccessorsExposeLoadedSequence`、`PresetsRejectDegenerateParameters`、`SetLegsNullClearsSequence`。
- 后续主代理追加：`maneuver_sequencer_init` 清零 legs 数组，消除 GCC -Wmaybe-uninitialized 假阳性（测试 TU 深度内联触发）。

### simulator.h（包D）
- 五个 runner 复位路径补辨识器重置（复用 simulator_t 不再带上一场模型，验收结论翻转消除）。
- metrics/采样 err 全改 `ar_angle_diff_deg` 抗 ±180° 回绕（stepDeg=−180 不再恒 INVALID）。
- run_maneuver/run_ident_trial 补 `simulator_valid_run_` 校验（消除 UB/SIGFPE）；空机动序列不再 vacuously completed。
- 7 处 `gain_schedule_set_table` 返回值检查（Kd<0 极点配置不再静默沿用默认表）。
- 新增 `control/sim/test_simulator_regressions.c`（19 断言，对旧头文件实测 9 条 FAIL 对照）。

### sim/main.c（包E）
- 退出码语义：用法/输入错误=2、性能 FAIL=1、PASS=0（help 已注明）；过短时长各模式统一 INVALID(2)；极点配置门槛移入实际使用 K/T 的分支；`--validate` 显式拒绝覆盖参数；take_val 拒绝 flag 形值；--leg/--seconds 整拍校验与显示失真修复。
- 新增 `control/tests/test_sim_cli.cpp`（6 用例进程内驱动 main.c）。
- 遗留第七项（扰动 sigma 注释）由主代理以 disturbances.h 注释更正落地（均匀峰值语义，实现不动）。

### tuner_debug_cli.c / tuner_debug_api.h（包F）
- N1（P1）：tick 回报增益拒绝（`ERR 增益无效 freezeReason=%d`）；N2（P2）：超 1023 字节行整条拒绝；N3（P2）：`next_double` 失败不写 *out；N4（P3）：数字端到端校验+多余 token 报错；N5（P1）：`force_baseline` 同步复位 ESC 测量状态（注释同步更正）；N6（P3）：调试原语解调相位与在线同因果；N7（P3）：void 原语改 bool 回报是否执行。
- 测试：test_tuner_debug_api.cpp +3 用例；test_debug_protocol.py +5 项（含 reset/forcebase/forcephase CLI 回归）。

### gain_schedule.h / param_store.h（包H）
- 插值阈值 1e-9 → span>0.0（微跨度表不再退化为阶跃）；`TinySpanTableStillInterpolates`。
- 设计裁决：默认参数（k=0,t=0）仅作运行时回退、不可保存，EEPROM 安全组须为标定产物——契约写入 param_store.h 注释与开发文档 §8.4，`DefaultParamsAreRuntimeFallbackOnlyAndCannotBeSaved` 锁定。
- 两份文档 set_table "截断"旧语义更正为"拒绝"。
- `TableAccessorsExposeLiveTable` 直通断言。

### Python 工具（包G）
- plot_sim.py：多文件+--polar 双图分别落盘；--no-multipane 无 polar 带 -o 拒绝；空 CSV 非零退出。
- animate_sim.py：NaN 掩码渲染不再崩溃；畸形单元格/短行显式报错。
- plot_convergence.py：--trueK/--trueT 成对与数量校验；load_csv 友好报错。
- tuner_debug_monitor.py：数值参数 positive_float 校验（--interval≤0 不再 busy-loop）。
- 新增 control/tools/tests/test_plot_tools.py（15 用例）。

### auto_tuner.h（包J，语义重构）
- 发现1（P2）：默认窗长 60 s → 2π/escFreq ≈ 125.66 s（恰 1 个载波周期），非整周期泄漏伪梯度消除（探针：grad_kp 波动缩小 58 倍，Kp 每窗移动 ≤0.05%）。
- 发现2（P2）：振荡超阈重构——确定性回退基线（基线不过让调度值，三候选全不过才 UNSAFE_CENTER+invalid），输出保持有效；新增冻结原因 `ESC_FROZEN_OSCILLATION=9`；新增 `auto_tuner_suspend_recovery`（保留振荡证据），core 恢复路径切换。
- 发现3（P3）：tick 每拍参数校验补全全部消费字段（escHPFtau>0、escStep>0、wU/wDu/maxUpdateFrac/absMinUpdate 有限非负、wn≤wnMax 等），违规首拍 INVALID_INPUT 拒帧。
- 测试空洞：振荡保守衰减分支（0.9/0.1 速率逐周期断言）、`EnabledAccessorPassthrough`、NO_BASELINE/NO_MODEL/DISABLED 冻结原因精确断言。
- 15 场景回归探针：非振荡场景新旧头文件输出逐字节一致。

### tuner_debug_accept.py（包K）
- 组3 对齐空窗 settle 守卫与新协议（dither 未开断言 ERR、forcephase 后补一拍载波确立相位、step 后补 accum 再 settle）。
- 子进程 5 s 响应超时、exe 缺失友好报错；断言失败退出码非零（`sys.exit(1 if FAIL else 0)`）。
- 实测 49 PASS / 0 FAIL，exit 0。

### debug_ui.html（包L + 包L2，JS 镜像对齐）
- 包L 14 项：极点配置/稳定门符号与有限性校验、增益所有权模型（escAmp 接入载波）、调度表补齐 14 行+中点插值、HEADING_REACHED 方向敏感、cloverleaf 死锁修复、机动执行 P7/P11/P13 镜像、PD 微分最短角、死区镜像、normDeg 周期化简、输入层校验、ECU 按钮下发、量化交集校验、启用/禁用覆盖位、辨识器归一化/自降频/dr_min 或项/P-floor。
- 包L2 4 项：默认窗长 2π/escFreq、振荡回退语义+OSCILLATION 冻结原因+osc 检测器镜像、tick 全字段校验、 suspend_recovery 恢复路径（recoveryPending）。
- 验证：gjs 探针包L 62/62、包L2 36/36、回归 67/67；对修复前版本对照 24+29 项 FAIL。test_debug_ui.cjs 新增 17 条回归（本机无 node，未执行）。

### 文档同步（主代理 + 文档包）
- 默认窗长 125.66 s 口径同步 7 个文件 24 处（开发文档、代码说明文档、UI README、ESC减参方案、工程分析、ESC导读、工程总体分析）。
- force_baseline 副作用描述、调度表用例计数 16、disturbances.h 噪声注释（均匀峰值）、pd_controller.h init_baseline 调用时机注释。

## 验证矩阵（最终状态）

| 检查 | 结果 |
|---|---|
| Release 构建 | 通过，零警告 |
| 完整 CTest | 204/206（新增 28 项），仅两项既有仿真性能失败（sim_all 慢船调节 35.72 s>30 s；sim_validate 调节时间+操舵频次 12/min>6），门限与口径未动 |
| ASan/UBSan CTest | 同 204/206，无 sanitizer 报告 |
| CLI 验收 tuner_debug_accept.py | 49/49，exit 0（失败场景 exit 非零已实测） |
| Python 工具测试 | 60/60 |
| JS（gjs 探针） | 包L+L2 全部通过；本机无 node，test_debug_ui.cjs 未执行 |

## 遗留与说明

- 两项仿真性能失败为既有门限问题，三轮修复均未触及门限与指标口径。
- WS 协议字段变化（id scope 增 beatSec/drMin，tuner scope 增 enabled）——若 ECU 端有消费方需同步。
- JS `pd_dt` 输入加 ≤0.5 s 上限（保护 JS 离线船模一阶积分器，C 端无此限）。
- `pdf_output/` 未随文档重生成；`graphify-out/` 图谱未更新。
- 探针全部留档 /tmp（各包交付记录内有清单），未入库。
