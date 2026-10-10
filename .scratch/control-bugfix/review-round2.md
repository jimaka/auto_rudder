第二轮代码审查（2026-10-10）

审查对象：`/home/jim/Desktop/auto_rudder`，提交 `62e56c7`。本轮列出首轮六项之外的 17 项遗漏，按独立根因归类，未修改仓库文件。部分问题已在项目历史工程报告中记录；本轮以当前 C99 源码重新复现，不据旧报告直接下结论。P1 表示应优先处理，P2 表示随后处理，不代表已经证明发生实船事故。

验证方式：直接编译 C99 最小复现；重新编译带 UBSan 的仿真器；执行调试工具；从当前 HTML 提取脚本，在 JavaScript 引擎中以模拟 DOM/WebSocket 执行控制逻辑。网页项未连接真实 ECU。

**R2-01 / P1：网页仿真默认启动第二拍即被 NaN 污染。**

位置：[debug_ui.html:318](/home/jim/Desktop/auto_rudder/control/ui/debug_ui.html:318)、[debug_ui.html:627](/home/jim/Desktop/auto_rudder/control/ui/debug_ui.html:627)。`State.sim` 没有初始化 `deltaCmd`，但首拍先调用 `simStep()`，随后才写入本拍命令。首拍的实际舵角变成 NaN，第二拍航向与舵令也变为 NaN。复现没有输入任何异常数值。应初始化仿真舵令，并明确首拍及重新启动时的状态初始化。

**R2-02 / P1：离线仿真数据进入 ECU 舵令通道。**

位置：[debug_ui.html:646](/home/jim/Desktop/auto_rudder/control/ui/debug_ui.html:646)、[debug_ui.html:697](/home/jim/Desktop/auto_rudder/control/ui/debug_ui.html:697)、[debug_ui.html:1017](/home/jim/Desktop/auto_rudder/control/ui/debug_ui.html:1017)。启动仿真后连接 ECU，连接处理没有停用本地仿真；控制循环覆盖刚收到的 ECU 传感器数据，然后发送本地计算的 `type=cmd` 舵令。独立复现中预先补齐初始 `deltaCmd=0` 以隔离 R2-01：注入 ECU 航向 120°、实际舵角 15°，执行一拍后变成接近 0°和 0°，mock WebSocket 收到本地舵令。只确认客户端发送行为，仓库没有 ECU 接收端，不能推断设备实际执行。应明确离线仿真与 ECU 监控的模式边界。

**R2-03 / P1：坏帧及模式暂停丢失真实时间，污染 Nomoto 辨识。**

位置：[nomoto_identifier.h:105](/home/jim/Desktop/auto_rudder/control/include/nomoto_identifier.h:105)、[autopilot_core.h:152](/home/jim/Desktop/auto_rudder/control/include/autopilot_core.h:152)。坏测量在 `elapsed += dtNow` 之前被拒绝；MANUAL/HOLD/普通机动期间不喂辨识器，恢复也未重新建立差分锚点。因此 `prev_r` 跨越的真实时间大于用于差分的 `beatDt`。收敛后进入手动 100 秒再恢复，实测 T 从 7.518616 变为 −0.001291，`valid=false`；相同端点按真实 101 秒处理时 T 为 7.583111。单独坏帧也能复现时间漏计。应区分时间推进与样本接纳，并在长暂停后重新播种锚点。

**R2-04 / P1：首次在线建基线使用了尚未施加 ESC 扰动的旧梯度。**

位置：[auto_tuner.h:541](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:541)、[auto_tuner.h:449](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:449)。无基线阶段已经累积成本并解调，但相位恒为零，实际没有注入载波。首次在线建基线又不清空这些样本。默认 50 Hz 下先喂 2999 拍恒定 10°误差，第 3000 拍提交有效 K=.2/T=8，基线 Kd=8.6 当拍就被旧窗口改为 7.971657，此前没有任何扰动响应样本。首次建基线也应清窗、清梯度并重对齐时钟。

**R2-05 / P1：稳定门检查未覆盖最终输出的 ESC 增益。**

位置：[auto_tuner.h:614](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:614)。稳定门通过后，输出阶段再叠加载波，没有检查整个扰动周期的包络。设置合法目标 `wn=wnMax=.5`、K=.2/T=8，基线成功；载波峰值附近实际 Kp=10.5，对应 wn=.512347538，调用同一个 `stability_check()` 返回 false。这里证明的是约束被绕过，不是闭环已经发散。应为整个载波周期留足裕量，或约束最终输出。

**R2-06 / P1：128 秒 ESC 窗口被 60 秒固定缓冲截断，成本与解调口径不一致。**

位置：[auto_tuner.h:51](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:51)、[auto_tuner.h:371](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:371)、[auto_tuner.h:438](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:438)、[simulator.h:504](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:504)。默认典型船 ESC/收敛试验将窗口设为 128 秒（6400 拍），缓冲只能保留 3000 拍。恒定误差 1°、舵角 0°的完整离散 ITAE 为 8190.72，实测 `last_j_` 只有 1799.4。解调仍累计整窗，但成本的时间权重在缓冲满后停在 60 秒，`compute_j()` 又给保留样本从零计时。影响实际解调和收敛评价。应使用完整窗口的在线累计值或容量匹配的存储，并独立维护窗口时间。

**R2-07 / P1：机动及高速停用没有正确结束 ESC 测量窗口。**

位置：[autopilot_core.h:179](/home/jim/Desktop/auto_rudder/control/include/autopilot_core.h:179)、[auto_tuner.h:580](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:580)、[auto_tuner.h:554](/home/jim/Desktop/auto_rudder/control/include/auto_tuner.h:554)。进入机动直接改 mode，没有清旧窗口；高速停用只改 enabled，计数和样本仍继续、旧解调不清。复现：低速累计 2999 拍后高速运行 60 秒，再恢复低速，记录的窗口 J=0，但用暂停前梯度把 Kp 从 1.6 改为 1.44。进入普通机动时也能观察到 window=2999、demod=2999 原样保留。应在这些生命周期边界明确丢弃或暂停整套一致的窗口状态。此项不同于首轮的振荡检测器历史未清。

**R2-08 / P1：参数范围校验完全遗漏增益调度表。**

位置：[param_store.h:164](/home/jim/Desktop/auto_rudder/control/include/param_store.h:164)。即使调用者遵循 `load→verify_crc→validate_range→应用调度表`，表内 `kp=NaN` 或负值仍全部通过。实测 NaN 表首拍产生 NaN 舵令；表内 Kp=−2 时，正 30°误差产生 −0.2°舵令。应逐行校验增益有限性、符号、速度区间及表结构。本项不是要求 load 自行调用范围检查；文档明确允许调用者另调，问题是检查函数本身漏字段。

**R2-09 / P2：PD 在误差 ±180°分支边界产生虚假微分。**

位置：[pd_controller.h:154](/home/jim/Desktop/auto_rudder/control/include/pd_controller.h:154)。误差已经归一化，但差分用普通减法。ref=0、实际航向 −179.9→+179.9°，物理变化为 −0.2°，对应误差变化率 +10°/s；当前原始差分为 −17990°/s，默认滤波后 −1635.45。隔离 D 项并放宽速率限幅的探针输出 −35°。应明确背向边界的连续化策略，避免把表示跳变当作实际运动；与首轮死区冻结为不同根因。

**R2-10 / P2：Search 负舵角时转向与下一航向目标相反。**

位置：[maneuver_sequencer.h:326](/home/jim/Desktop/auto_rudder/control/include/maneuver_sequencer.h:326)。`d_max=-20` 会生成 −90°转向阈值，但下一直航目标始终加 +90°。起始航向 0°，实际完成 −90°转向后，下段却要求 +90°，相差 180°。应使计划航向增量与转向符号一致。

**R2-11 / P1：操舵频次漏计零点换舵，可使超标工况通过验收。**

位置：[simulator.h:313](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:313)、[simulator.h:1121](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:1121)。只统计相邻严格异号，漏掉 `+.1→0→−.1`。实测 `--dist --K .08 --T 4` 报告 1.50 次/min、ALL PASS；同一 6000 行/120 秒 CSV 保留最近非零符号重新统计为 13 次，即 6.5 次/min，超过现有 6 次门限。即使沿用代码当前的左右换舵口径，也存在漏计。应保留最近非零符号并用独立序列验证指标。

**R2-12 / P1：未执行有效阶跃试验也会 ALL PASS。**

位置：[simulator.h:74](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:74)、[simulator.h:174](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:174)、[simulator.h:225](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:225)。`--all --seconds .001` 实际零拍；`--all --seconds 9` 尚未到第 10 秒施加阶跃。两者均三个场景全 PASS、退出 0。应要求存在实际阶跃及足够观察数据，区分 INVALID/PASS/FAIL。

**R2-13 / P1：ESC 尚未完成任何窗口，专项验收已 PASS。**

位置：[main.c:287](/home/jim/Desktop/auto_rudder/control/sim/main.c:287)、[simulator.h:556](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:556)。`--esc --seconds 40` 返回 PASS；基线第 13 秒建立，窗口 128 秒，尚无窗口结算。当前 `gainsMoved` 包含极点配置接管和载波变化，不能证明执行过 ESC 梯度更新。应独立检查真实结算/接受次数；若宣称收敛，还需模型误差和性能对照。

**R2-14 / P2：小正数航段周期导致整数除零。**

位置：[simulator.h:511](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:511)、[simulator.h:520](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:520)、[simulator.h:711](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:711)。`--esc --leg .001 --seconds 1` 和对应 `--tune` 均被参数解析接受，但 `int(.001/.02)=0` 随后参与取模。UBSan 报 division by zero。应校验转换后的拍数至少为 1，并检查有限性及整数范围。

**R2-15 / P2：请求 CSV 导出失败，进程仍以成功退出。**

位置：[simulator.h:341](/home/jim/Desktop/auto_rudder/control/sim/simulator.h:341)、[main.c:417](/home/jim/Desktop/auto_rudder/control/sim/main.c:417)。输出目录不存在时，底层只打印警告，上层继续打印“CSV 导出”和 ALL PASS、退出 0，没有生成文件。应把导出错误返回调用者，区分控制结果与产物生成结果。

**R2-16 / P2：监控器输入 help 后请求与响应错位。**

位置：[tuner_debug_monitor.py:71](/home/jim/Desktop/auto_rudder/control/tools/tuner_debug_monitor.py:71)、[tuner_debug_cli.c:30](/home/jim/Desktop/auto_rudder/control/tools/tuner_debug_cli.c:30)。监控器一条命令只读取一行，CLI help 输出多行。真实进程复现：help 返回首行后，baseline 命令收到“---- 观测 ----”，随后 status 返回 None；后续命令结果继续滞后。应给响应明确结束标记/帧边界，或在协议层单独处理 help。

**R2-17 / P2：Python 图表的调节时间比仿真器多算阶跃前等待时间。**

位置：[plot_sim.py:78](/home/jim/Desktop/auto_rudder/control/tools/plot_sim.py:78)。`settle_s` 使用最后越界的绝对时间，没有减去阶跃施加时间。当前典型场景实际输出 17.44 秒，同一 CSV 经 Python 得到 27.44 秒，正好多出 10 秒等待段。应只统计阶跃后数据并减去阶跃时刻，统一两个指标实现。

复现资料：

- [当前 C99/仿真命令原始输出](/tmp/auto_rudder_second_review_evidence.txt)
- [首次基线、模式暂停、高速暂停探针](/tmp/auto_rudder_audit_round2_tuner.c)
- [最终稳定门、128 秒窗口、坏帧时间探针](/tmp/auto_rudder_second_tuner_boundaries.c)
- [Search 与调度表校验探针](/tmp/auto_rudder_second_maneuver_store.c)
- [角度边界微分探针](/tmp/auto_rudder_second_pd_probe.c)
- [网页脚本探针（摘取当前 HTML，模拟 DOM/WebSocket）](/tmp/auto_rudder_second_ui_probe.js)
- [频次误判的完整 CSV](/tmp/ar_sim_audit2_freq_falsepass.csv)

从仓库根目录编译任一 C 探针，例如：

```sh
cc -std=c99 -Wall -Wextra -I control/include /tmp/auto_rudder_second_tuner_boundaries.c -lm -o /tmp/auto_rudder_second_tuner_boundaries
/tmp/auto_rudder_second_tuner_boundaries
```

仿真器的 UBSan 编译命令：

```sh
cc -std=c99 -O1 -g -fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all -I control/include control/sim/main.c -lm -o /tmp/ar_sim_audit2
```

已经排除：Williamson 的 −180°本段增量、Zigzag 逐段 ±φz 为文档明确的当前设计，未当作 bug。旧报告中监控字段别名不匹配已由当前 `STATUS_ALIASES` 修复，未重复列入。当前结论不表示项目已完成全覆盖审计，也不将全部问题归因于 C99 迁移。
