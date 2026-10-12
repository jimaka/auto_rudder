# 最严重三项问题的修复记录

开始：2026-10-10；最终验证：2026-10-12；实施前 HEAD：`5262441`。

本轮范围为 R1-01（异常航向卡死/污染）、R1-02（进入机动舵令跳变）、R1-03（量化破坏限幅/限速）。其他问题继续按 [spec.md](spec.md) 跟踪。

## 行为变化

- 角度归一化改为有限值检查和 `fmod`，保留原边界约定。非有限角度返回 NaN；巨大有限角度差先归一化操作数，不再溢出或死循环。
- PD 的异常输入保持上一有限输出，恢复时重新初始化微分。Core 在辨识、调参和机动推进前拒绝本模式需要的异常传感器值、无效参考和无效周期。保向恢复后不跨故障区间差分，保留辨识模型和调参基线。
- 机动遭遇异常时取消当前序列并进入 HOLD；辨识试验标记 FAILED。恢复数据不会自动续跑，须重新启动机动；单纯切回机动模式也不能复活旧序列。
- `start_maneuver`、`start_identify_trial` 和显式切入自动模式共用模式入口。首个成功自动周期以实际舵角建立限速基准；被拒绝的首拍不会消费该基准。自然完成机动仍保留输出连续性和辨识结果。
- PD 的 `update`、死区回中和 `saturate` 共用最终输出限制：在幅值与单拍速率区间的交集内选择量化格点，并复查最终输出。不能安全表示或没有合法格点时，保持旧舵令并报告错误。

## 接口约定

```c
autopilot_output_t out = autopilot_core_step_checked(&core, &sensor, dt);
/* out.valid=false：没有可信舵令，rudderCmdDeg=0 只是占位，不能执行。
 * out.valid=true && status!=AP_CONTROL_OK：保持上一有效舵令并报告故障。
 * status==AP_CONTROL_OK：正常舵令。 */
```

`autopilot_core_output()` 查询最近输出及状态。旧 `autopilot_core_step()` 保留返回 double 的兼容行为，但不能单靠其返回值识别上电未就绪和降级状态；新增 IO 接入应使用 checked 接口。仓库中的仿真有效输入路径保持原有调用兼容；没有在本轮实现外部 ECU 接收端。

新增 `pd_controller_try_set_params()`、`pd_controller_try_set_dt()`，失败保留原配置和控制状态，通过返回值及 `pd_controller_status()` 报错。旧 void 设置接口保留，但调用者应立即检查状态，后续成功操作会刷新状态。

- 量化必须满足 `quant <= ddMax * dt`，并具有可表示的格点索引。
- `8°/s × .02s = .16°`，配 `.1°` 量化时，最大格点步进为 `.1°`。
- `1°/s × .02s = .02°` 配 `.1°` 量化被拒绝；使用 `.01°` 量化可连续推进。
- Core 的动态周期验证失败时，本拍不继续使用旧周期推进控制。

## 验证

正式回归覆盖异常值与巨大角度、异常后连续 1000 拍恢复、两种航段和两种启动接口的实际舵角基准、首拍拒绝后的恢复、故障序列不能复活，以及量化格点、非整格幅值、非格点实际舵角、参数拒绝和浮点边界。

| 检查 | 结果 |
|---|---|
| Release 构建 | 通过 |
| 单元测试 | 171/171 通过（首批修复后 143 项，后续批次再增 28 项） |
| 完整 CTest | 176/178 通过，仅下面两项既有仿真性能失败 |
| ASan/UBSan 完整 CTest | 同为 176/178；无 AddressSanitizer / UndefinedBehaviorSanitizer 报告 |
| CLI 验收 | 48/49 通过（组3 settle 期望与空窗 settle 新守卫未对齐，列入新一轮修复清单；另脚本断言失败时退出码仍为 0） |
| Python 工具测试 | 40/40 通过 |
| PD 数值尺度独立探针 | 955 组有效参数 × 19 个非格点基准，无越限失败 |
| 纯 C99 checked API 与 diff 检查 | 通过 |

原有两项仿真性能失败仍保留：`sim_all` 的慢船调节时间为 35.72s；`sim_validate` 同时有慢船调节时间及典型扰动操舵频次 12/min 不达标。本轮没有修改这些门限或指标口径。

纯 C99 checked API 探针使用 `-std=c99 -Wall -Wextra -Wpedantic -Werror` 编译并运行通过。ASan/UBSan 使用项目既有配置；运行环境不支持 LeakSanitizer 的进程跟踪，构建时与 CTest 一样禁用 leak 检测，不能据此声称完成泄漏检测。

复测命令：

```sh
cmake --build control/build -j4
ctest --test-dir control/build --output-on-failure
python3 control/tools/tuner_debug_accept.py
MPLBACKEND=Agg python3 -m unittest discover -s control/tools/tests -v
ASAN_OPTIONS=detect_leaks=0 LSAN_OPTIONS=detect_leaks=0 cmake --build control/build-asan -j4
ASAN_OPTIONS=detect_leaks=0 LSAN_OPTIONS=detect_leaks=0 ctest --test-dir control/build-asan --output-on-failure
```

两条完整 CTest 命令预期因上述性能失败返回 8，不应将退出码描述为全绿。
