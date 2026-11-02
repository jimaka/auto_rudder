/* autopilot_bridge.c
 * ship_platform.h 板级钩子的 U2A16 实现。
 * 设计原则：任何未就绪的硬件通路都“失效导向安全”——
 *   传感器桩返回 NaN/无效时效，ship_platform_command 恒返回未受理，
 *   使 autopilot_task 的安全网把系统保持在 MANUAL 并禁止输出。
 */
#include "autopilot_bridge.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <string.h>

#if AP_BRIDGE_ENABLE_SCH1_RATE
#include "SCH1.h"         /* Sch1_*Protocol* 帧类型、REG_RATE_Z1 */
#include "Bsp_Spi_Api.h"  /* Bsp_Spi_SendAndRead */
#include "CommLib.h"      /* Little2Big */
#endif

/* OSTM0 递减计数器（0xFFBF0004，见 dr7f702300.dvf.ASM_part.h: OSTM0CNT）。
 * OSTM0 即 FreeRTOS tick 源（port.c prvSetupTimerInterrupt → Bsp_Timer_Start），
 * interval 模式自 CMP=79999 递减至 0 触发 1 ms 中断（Config_OSTM0），
 * 故每 tick 恒为 80000 计数、每 us 恒为 80 计数，与绝对时钟频率无关。 */
#define AP_OSTM0_CNT              (*(volatile uint32_t *)0xFFBF0004u)
#define AP_OSTM0_COUNTS_PER_TICK  80000u
#define AP_OSTM0_COUNTS_PER_US    (AP_OSTM0_COUNTS_PER_TICK / 1000u)

static volatile bool         g_output_inhibited = true;   /* 上电即禁止输出 */
static volatile bool         g_fault_latched = false;
static volatile ship_fault_t g_last_fault = SHIP_FAULT_INIT;
static volatile bool         g_auto_requested = false;    /* TODO 模式开关接入前恒 MANUAL */
static double                g_target_heading_deg = 0.0;
static int                   g_sea_state = 0;
static double                g_last_rudder_cmd_deg = 0.0;
static uint32_t              g_rate_stamp_us = 0;

static bool ap_bridge_flash_read(uint8_t *buf, size_t len, void *user);
static bool ap_bridge_flash_write(const uint8_t *buf, size_t len, void *user);
static uint32_t ap_bridge_clock_s(void *user);

#if AP_BRIDGE_ENABLE_SCH1_RATE
/* SCH1.c 已实现但未在 SCH1.h 声明的 48-bit 帧 CRC8。 */
extern uint8_t SCH1_CRC8(uint64_t SPIframe);

#define AP_SCH1_SPI_CH    SPI_CH1  /* 与 SCH1.c DEVICE1_SPI_CH 一致 */
#define AP_SCH1_DEV_ADDR  0u       /* 与 SCH1.c DEVICE1_ADDRESS 一致 */
/* SCH16T-K10 Rate1 灵敏度 2621.44 LSB/(°/s)（±300°/s、20-bit）。
 * TODO(标定): 按实装型号核对（K01 为 13107.2 LSB/(°/s)）并标定零偏与安装符号。 */
#define AP_SCH1_RATE1_SENSITIVITY 2621.44

/* 读 SCH1 48-bit 寄存器。SCH16T 协议寄存器数据在下一帧返回：
 * 第一次全双工发出请求（响应为残留帧，丢弃），第二次重发同一请求，响应即目标数据。
 * TODO(硬件验证): Bsp_Spi_SendAndRead 的 CS 帧界/字节间时序需示波器确认。 */
static bool ap_sch1_read_reg_s32(uint8_t reg, int32_t *out)
{
    Sch1_TxProtocol_Spi48Bf tx;
    Sch1_RxProtocol_Spi48Bf rx;
    uint8_t buf[6];
    int i;
    uint32_t raw;

    tx.DoubleWord = 0;
    tx.Bits.TA8_9 = AP_SCH1_DEV_ADDR;
    tx.Bits.TA0_7 = reg;
    tx.Bits.RW = 0;       /* 读 */
    tx.Bits.FixZero = 0;
    tx.Bits.FT = 1;       /* 48-bit 帧 */
    tx.Bits.AE = 0;
    tx.Bits.DATAI = 0;
    tx.Bits.CRC8 = SCH1_CRC8(tx.DoubleWord);
    Little2Big(tx.Bytes, 6);  /* RH850 小端 → 线上 MSB 先出 */

    for (i = 0; i < 2; ++i) {
        memcpy(buf, tx.Bytes, sizeof(buf));
        Bsp_Spi_SendAndRead(AP_SCH1_SPI_CH, buf, sizeof(buf));
        memcpy(rx.Bytes, buf, sizeof(buf));
        Little2Big(rx.Bytes, 6);
    }
    if (rx.Bits.CRC8 != SCH1_CRC8(rx.DoubleWord)) return false;
    if (rx.Bits.SA0_7 != reg || rx.Bits.D != 1u) return false;  /* 须为传感器数据帧 */
    raw = ((uint32_t)(rx.DoubleWord >> 8)) & 0xFFFFFu;          /* DATAO: 20-bit */
    if (raw & 0x80000u) raw |= 0xFFF00000u;                     /* 符号扩展 */
    *out = (int32_t)raw;
    return true;
}
#endif /* AP_BRIDGE_ENABLE_SCH1_RATE */

/* 转向率 r（°/s）：SCH1 Z 轴角速度。通路默认关闭（见头文件开关注释），
 * 关闭或读失败均返回 false → rateDegS 记为无效。 */
static bool ap_bridge_read_rate_degs(double *rate_degs)
{
#if AP_BRIDGE_ENABLE_SCH1_RATE
    int32_t raw;
    if (!ap_sch1_read_reg_s32(REG_RATE_Z1, &raw)) return false;
    *rate_degs = (double)raw / AP_SCH1_RATE1_SENSITIVITY;
    g_rate_stamp_us = ship_platform_monotonic_us();
    return true;
#else
    (void)rate_degs;
    /* TODO: 完成 SCH1 初始化/互斥/帧界验证后置 AP_BRIDGE_ENABLE_SCH1_RATE=1。 */
    return false;
#endif
}

bool ship_platform_init(void)
{
    /* 上电即保持输出禁止（g_output_inhibited 初值 true）。
     * 单调时钟（OSTM0）由内核 tick 启动，无需另行初始化。
     * TODO: 舵机执行器通路就绪后，此处必须先物理撤销其输出权限（联锁有效）。 */
    return true;
}

bool ship_platform_load_config(ship_config_t *config)
{
    /* 编译期默认配置。
     * TODO: data flash 标定参数通道就绪后改为读取固化配置（经 param_store_load，
     *       并在此做独立校验），不得直接沿用默认值交付。
     * PD 默认值出处: control/include/pd_controller.h pd_controller_default_params()
     * 增益表出处:   control/sim/main_stm32.c（Nomoto k=0.2、t=8.0 s，
     *               ζ=0.85、ωn=0.25 极点配置 → kp=2.5、kd=12.0） */
    size_t i;
    config->pd = pd_controller_default_params();  /* Kp1.0 Kd0.5 dMax35 ddMax10 dz0.3 tau0.2 quant0.1 dt0.02 */
    config->gain_count = 4;
    for (i = 0; i < config->gain_count; ++i) {
        config->gains[i].speed_min = 0.0;
        config->gains[i].speed_max = 100.0;
        config->gains[i].sea_state = (int)i;
        config->gains[i].kp = 2.5;
        config->gains[i].kd = 12.0;
    }
    config->period_us = 20000u;       /* 50 Hz，与 pd.dt=0.02 一致 */
    config->max_sensor_age_us = 100000u;  /* 各测量量允许的最大时效 100 ms */
    config->min_cycle_us = 18000u;    /* 周期抖动下界（tick 量化 1 ms 之外留裕度） */
    config->max_cycle_us = 24000u;    /* 周期抖动上界 TODO: 按实载调度实测收紧 */
    return true;
}

uint32_t ship_platform_monotonic_us(void)
{
    uint32_t t0 = (uint32_t)xTaskGetTickCount();
    uint32_t cnt = AP_OSTM0_CNT;
    uint32_t t1 = (uint32_t)xTaskGetTickCount();
    if (t0 != t1) {              /* 跨 tick 竞争：以新 tick 重读计数器 */
        t0 = t1;
        cnt = AP_OSTM0_CNT;
    }
    if (cnt > AP_OSTM0_COUNTS_PER_TICK - 1u) cnt = AP_OSTM0_COUNTS_PER_TICK - 1u;
    return t0 * 1000u + (AP_OSTM0_COUNTS_PER_TICK - 1u - cnt) / AP_OSTM0_COUNTS_PER_US;
}

bool ship_platform_read(ship_input_t *input)
{
    /* 原子一致性：当前仅控制任务一个调用方，无需锁。
     * TODO: ISR/其他任务的生产者接入后需加临界区保证快照一致。 */
    const uint32_t now = ship_platform_monotonic_us();
    double rate;

    if (ap_bridge_read_rate_degs(&rate)) {
        input->sensor.rateDegS = rate;
        input->rate_age_us = now - g_rate_stamp_us;
    } else {
        input->sensor.rateDegS = NAN;
        input->rate_age_us = UINT32_MAX;
    }

    /* TODO: 绝对航向——罗经/AHRS NMEA 报文 → UART0（Bsp_Uart 驱动就绪未初始化）。 */
    input->sensor.headingDeg = NAN;
    input->heading_age_us = UINT32_MAX;
    /* TODO: 舵角反馈——电位计/编码器 → ADCJ（无 ADC 驱动）或 CAN（Bsp_Can 就绪未初始化）。 */
    input->sensor.rudderDeg = NAN;
    input->rudder_age_us = UINT32_MAX;
    /* TODO: 船速——计程仪 NMEA → UART，或主机/GPS → CAN。 */
    input->sensor.speedKn = NAN;
    input->speed_age_us = UINT32_MAX;
    /* TODO: 海况——手动档位开关或波浪估计模块；当前默认 0。 */
    input->sensor.seaState = g_sea_state;

    input->target_heading_deg = g_target_heading_deg;
    input->auto_requested = g_auto_requested;
    /* TODO: 驾驶员授权链路（钥匙开关/驾控台握手）与舵机就绪（液压/伺服自检）均未接入。 */
    input->operator_authorized = false;
    input->steering_ready = false;
    return true;
}

void ship_platform_inhibit(void)
{
    g_output_inhibited = true;
    /* TODO: 舵机使能/液压旁通的硬件联锁待接入；接入后必须在此物理撤销输出权限。
     *       本函数必须幂等，且不得隐含“0° 或保持当前舵角即安全”。 */
}

bool ship_platform_command(double rudder_deg)
{
    g_last_rudder_cmd_deg = rudder_deg;  /* 仅记录便于调试观察 */
    /* TODO: 舵机 PWM 输出——TAUD 驱动待开发；接入后须在此原子复查联锁与授权再下发，
     *       false 表示无已验证受理，外部安全通路须独立动作。 */
    return false;
}

void ship_platform_fault(ship_fault_t fault)
{
    /* 非阻塞记录（调试器/诊断可读）。TODO: 上报通道（CAN 诊断/声光告警）。 */
    g_last_fault = fault;
    g_fault_latched = true;
}

void ap_bridge_param_store_init(param_store_t *store)
{
    param_store_init(store, ap_bridge_flash_read, ap_bridge_flash_write,
                     ap_bridge_clock_s, NULL);
}

static bool ap_bridge_flash_read(uint8_t *buf, size_t len, void *user)
{
    /* TODO: data flash 驱动待开发（U2A16 片上 data flash 或外置 EEPROM）。 */
    (void)buf; (void)len; (void)user;
    return false;
}

static bool ap_bridge_flash_write(const uint8_t *buf, size_t len, void *user)
{
    /* TODO: data flash 驱动待开发；写事务须保证掉电安全（param_store 契约）。 */
    (void)buf; (void)len; (void)user;
    return false;
}

static uint32_t ap_bridge_clock_s(void *user)
{
    (void)user;
    return ship_platform_monotonic_us() / 1000000u;
}

bool ap_bridge_fault_latched(void)
{
    return g_fault_latched;
}

ship_fault_t ap_bridge_last_fault(void)
{
    return g_last_fault;
}

void ap_bridge_set_auto_request(bool enable, double target_heading_deg)
{
    g_target_heading_deg = target_heading_deg;
    g_auto_requested = enable;
}

void ap_bridge_set_sea_state(int sea_state)
{
    g_sea_state = sea_state;
}
