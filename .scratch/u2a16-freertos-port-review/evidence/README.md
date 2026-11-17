# 二次审查的宿主复现

这些程序直接编译当前控制任务/算法头文件，以模拟平台注入时序和配置边界；不是完整 FreeRTOS 仿真，也不代表 RH850 板端性能。

从仓库根目录执行：

```bash
mkdir -p /tmp/u2a_review_evidence
for name in task_io_budget config_dt_boundary memory_probe; do
  gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -I.scratch/u2a16-freertos-port-review/evidence/mock \
    -IU2A16_FreeRTOS/Src/User/App/autopilot \
    -IU2A16_FreeRTOS/Src/User/App/autopilot/inc \
    .scratch/u2a16-freertos-port-review/evidence/$name.c \
    -lm -o /tmp/u2a_review_evidence/$name
done
/tmp/u2a_review_evidence/task_io_budget 0
/tmp/u2a_review_evidence/task_io_budget 1
/tmp/u2a_review_evidence/config_dt_boundary 0 0
/tmp/u2a_review_evidence/memory_probe
```

当前版本的关键输出：

- `task_io_budget 0`：第2、3拍均在61000µs受理命令，分别0.2、0.4度，faults=0。
- `task_io_budget 1`：第2拍读入年龄99ms，提交时实际年龄118ms，faults=0；用于说明年龄契约的时点差异。
- `config_dt_boundary 0 0`：无无效输入注入，第3拍19ms间隔触发CONTROL/PD_ERROR；配置允许18–24ms。
- `memory_probe`：宿主core=75384字节，三数组净载荷72000字节；每次模式切换清零72000字节。

时序mock只覆盖本次0回绕、单任务延时到期/补跑的反例；没有验证内核抢占、中断、FPU或完整tick回绕。计时用注入的模拟微秒值，不是宿主执行耗时。程序用于展示审查反例，修复后应将这些输出改为有明确预期的回归断言。
