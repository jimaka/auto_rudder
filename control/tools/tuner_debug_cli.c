/* tuner_debug_cli.c
 * 实船调试命令行：每行一条命令，每条命令恰好调用 tuner_debug_api 的一个功能。
 * 用法：
 *   交互：  ./ar_tuner_debug            （stdin/stdout，可经 ssh/串口终端使用）
 *   脚本：  ./ar_tuner_debug < cmds.txt （输出为 key=value 行，便于上位机解析）
 * 输出约定：成功 "OK ..."，失败/拒绝 "ERR <原因>"；观测类输出 key=value 序列。
 *
 * C 移植说明：std::istringstream 的 >> 解析改为空白分词 + strtod；
 * std::string 改为定长字符数组/strcmp；std::getline 改为 fgets（定长缓冲）。
 */
#include "tuner_debug_api.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>
#ifdef _WIN32
  #include <io.h>
  #define AR_ISATTY _isatty
  #define AR_STDIN_FILENO 0
#else
  #include <unistd.h>
  #define AR_ISATTY isatty
  #define AR_STDIN_FILENO STDIN_FILENO
#endif

/* 典型船参数（settle 命令缺省辨识估计用） */
static const double K_SHIP_DEFAULT = 0.2;
static const double T_SHIP_DEFAULT = 8.0;

static const char help_text[] =
        "实船调试命令（每条命令=一个功能，可任意顺序单独调用）\n"
        "---- 观测 ----\n"
        "  status                              全量快照（增益/基线/ESC/窗口/振荡）\n"
        "  j                                   当前窗口 ITAE 代价\n"
        "  osc                                 实测振荡峰-峰幅值 (deg)\n"
        "  params                              当前调参参数表\n"
        "  setparam <名称> <值>                修改单个调参参数（会复位调参器状态！）\n"
        "                                      可选: zeta wn escAmp escFreq escStep hpfTau\n"
        "                                      lpfTau wU wDu maxUpdateFrac absMinUpdate\n"
        "                                      zetaMin wnMax oscMax highSpeedKn windowSec dt\n"
        "---- 层2 单功能 ----\n"
        "  pole <K> <T> [zeta wn]              极点配置解析解（默认 ζ=0.85 ωn=0.2）\n"
        "  check <K> <T> <Kp> <Kd> <osc>       稳定门四条件判定\n"
        "  baseline <K> <T>                    一次性建基线（试验收官语义）\n"
        "  eval <K> <T> <osc> <driftGate> <forceRebase>   辨识评估原语\n"
        "---- ESC 各环节 ----\n"
        "  dither <Kp> <Kd>                    对给定增益打一拍载波，返回叠加后值\n"
        "  accum <e_deg> <delta_deg> [oscOk]   喂一拍样本（成本/振荡/解调）\n"
        "  step <Kp> <Kd>                      做一次窗末梯度结算，返回新增益\n"
        "  settle [valid K T]                  做一次窗末裁决（结算+稳定门+接受/回退）\n"
        "  clamp <new> <old>                   单次更新限幅\n"
        "---- 振荡检测 ----\n"
        "  oscfeed <e_deg>                     只喂振荡检测器\n"
        "  oscreset                            清零振荡检测器\n"
        "---- 回退/重锚/生命周期 ----\n"
        "  revert                              取回基线增益\n"
        "  rebase                              ESC 积分/测量状态重锚\n"
        "  suspend                             模式挂起（清测量、留基线）\n"
        "  reset                               全量复位\n"
        "---- 主流程（与在线行为一致） ----\n"
        "  tick <ref> <heading> <rudder> <speedKn> <dt> <sKp> <sKd> [exc valid K T]\n"
        "                                      跑一拍完整编排，返回本拍增益\n"
        "---- 强制注入（旁路稳定门，仅调试！） ----\n"
        "  forcegains <Kp> <Kd>                直接改写当前增益\n"
        "  forcebase <Kp> <Kd>                 直接改写基线并置基线标志\n"
        "  forcephase <rad>                    直接改写载波相位\n"
        "  forcegrad <gKp> <gKd>               直接改写梯度积分器\n"
        "  forceenabled <0|1>                  直接置速度门控标志（单环节调试前置）\n"
        "---- 其他 ----\n"
        "  help                                本说明\n"
        "  help_machine                        单行帮助（换行转义为 \\n）\n"
        "  quit                                退出\n";

static void print_help(void) {
    fputs(help_text, stdout);
}

/* 监控器协议：整条帮助只占一行，避免后续 status 读到帮助的残余行。 */
static void print_help_machine(void) {
    const char* p;
    fputs("OK help=", stdout);
    for (p = help_text; *p; ++p) {
        if (*p == '\n') fputs("\\n", stdout);
        else if (*p == '\\') fputs("\\\\", stdout);
        else putchar(*p);
    }
    putchar('\n');
}

static void print_snapshot(const tuner_debug_snapshot_t* s, double currentJ) {
    printf("OK curKp=%.6f curKd=%.6f baseKp=%.6f baseKd=%.6f baseK=%.4f baseT=%.4f "
           "established=%d enabled=%d phase=%.4f gradKp=%.10g gradKd=%.10g lastJ=%.10g "
           "hpfY=%.10g demodKp=%.4f demodKd=%.4f demodN=%u win=%u samples=%zu "
           "refAge=%.1f osc=%.4f currentJ=%.10g "
           "elapsedSec=%.10g sampleCount=%" PRIu64 " lastWindowSec=%.10g lastWindowSamples=%" PRIu64 " "
           "settledWindows=%" PRIu64 " acceptedWindows=%" PRIu64 " revertedWindows=%" PRIu64 " "
           "escActive=%d freezeReason=%d\n",
           s->curKp, s->curKd, s->baselineKp, s->baselineKd, s->baseK, s->baseT,
           s->baselineEstablished, s->enabled, s->escPhase, s->gradKp, s->gradKd,
           s->lastJ, s->hpfY, s->demodKpSum, s->demodKdSum, s->demodCount,
           s->winCounter, s->windowSamples, s->refAgeSec, s->oscAmplitude, currentJ,
           s->elapsedSec, s->sampleCount, s->lastWindowSec, s->lastWindowSamples,
           s->settledWindows, s->acceptedWindows, s->revertedWindows,
           s->escActive, s->freezeReason);
}

static void print_params(const auto_tuner_params_t* p) {
    printf("OK zeta=%.3f wn=%.3f escAmp=%.3f escFreq=%.3f escStep=%.3f "
           "hpfTau=%.2f lpfTau=%.2f wU=%.4f wDu=%.4f maxUpdateFrac=%.2f "
           "absMinUpdate=%.4f zetaMin=%.2f wnMax=%.2f oscMax=%.1f "
           "highSpeedKn=%.1f windowSec=%.1f dt=%.3f\n",
           p->zeta, p->wn, p->escAmp, p->escFreq, p->escStep, p->escHPFtau,
           p->escLPFtau, p->wU, p->wDu, p->maxUpdateFrac, p->absMinUpdate,
           p->zetaMin, p->wnMax, p->oscMax, p->highSpeedDeactivateKn,
           p->windowSec, p->dt);
}

/* 取下一个空白分隔的 token（就地切分 line 缓冲），无 token 返回 NULL */
static char* next_token(char** cursor) {
    char* s = *cursor;
    while (*s && isspace((unsigned char)*s)) ++s;
    if (*s == '\0') { *cursor = s; return NULL; }
    char* start = s;
    while (*s && !isspace((unsigned char)*s)) ++s;
    if (*s) { *s = '\0'; ++s; }
    *cursor = s;
    return start;
}

/* 读取一个十进制 double：1=成功；0=无 token；-1=token 非法（非数字/尾垃圾/十六进制浮点）。
 * 失败一律不写 *out——调用方预备的缺省值不受污染。 */
static int next_double(char** cursor, double* out) {
    const char* tok = next_token(cursor);
    const char* p;
    char* end = NULL;
    double val;
    if (!tok) return 0;
    for (p = tok; *p; ++p) {
        if (*p == 'x' || *p == 'X') return -1;  /* strtod 会静默接受 0x… 十六进制浮点 */
    }
    val = strtod(tok, &end);
    if (end == tok || *end != '\0') return -1;  /* 端到端校验：尾垃圾视为非法 */
    *out = val;
    return 1;
}

/* 从行缓冲读取 n 个 double，不足或含非法 token 返回 false */
static bool read_n(char** cursor, double* out, int n) {
    for (int i = 0; i < n; ++i) {
        if (next_double(cursor, &out[i]) != 1) return false;
    }
    return true;
}

/* 可选 double：无 token 返回 true（*out 保持调用方预备的缺省值）；token 非法返回 false */
static bool read_optional(char** cursor, double* out) {
    return next_double(cursor, out) >= 0;
}

/* 行尾校验：应有参数读完后不再剩 token，否则属多余参数 */
static bool at_line_end(char** cursor) {
    return next_token(cursor) == NULL;
}

static void err_extra_args(void) { printf("ERR 多余参数（'help' 查看命令用法）\n"); }
static void err_bad_number(void) { printf("ERR 参数非法（需十进制数字，或省略用缺省值）\n"); }

int main(void) {
    auto_tuner_t tuner;
    auto_tuner_init(&tuner);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &tuner);
    char line[1024];
    /* 仅交互终端打印横幅与提示符——脚本/管道模式保持输出纯净（key=value 可解析） */
    const bool interactive = AR_ISATTY(AR_STDIN_FILENO) != 0;
    if (interactive) printf("ar_tuner_debug ready. 'help' 查看命令表。\n");

    for (;;) {
        if (interactive) printf("> ");
        /* 复现 C++ cin/cout 的 tie 语义：每次请求输入前冲刷 stdout。
         * 管道/脚本模式（stdout 全缓冲）下缺了它，驱动端会读不到响应而死锁。 */
        fflush(stdout);
        if (!fgets(line, sizeof line, stdin)) break;
        /* 缓冲读满且无换行 = 输入行超长：整条拒绝并丢弃残余，避免残余被拆成
         * 第二条命令静默执行（上位机协议每命令一行，错位会污染整个响应流）。
         * 恰好填满缓冲的合法行（下一字符即换行/EOF）不受影响。 */
        {
            const size_t len = strlen(line);
            if (len == sizeof line - 1 && line[len - 1] != '\n') {
                int c = fgetc(stdin);
                if (c != '\n' && c != EOF) {
                    while ((c = fgetc(stdin)) != '\n' && c != EOF) {}
                    printf("ERR 行超长（单条命令不超过 %zu 字节），已丢弃该输入行\n",
                           sizeof line - 1);
                    continue;
                }
            }
        }
        char* cursor = line;
        char* cmd = next_token(&cursor);
        if (!cmd) continue;

        if (strcmp(cmd, "quit") == 0 || strcmp(cmd, "exit") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            break;
        }
        if (strcmp(cmd, "help") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            print_help();
            continue;
        }
        if (strcmp(cmd, "help_machine") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            print_help_machine();
            continue;
        }

        /* ---- 观测 ---- */
        if (strcmp(cmd, "status") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
            print_snapshot(&s, tuner_debug_api_current_j(&api));
            continue;
        }
        if (strcmp(cmd, "j") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK J=%.6f\n", tuner_debug_api_current_j(&api));
            continue;
        }
        if (strcmp(cmd, "osc") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK osc=%.4f\n", tuner_debug_api_osc_amplitude(&api));
            continue;
        }
        if (strcmp(cmd, "params") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            print_params(tuner_debug_api_params(&api));
            continue;
        }
        if (strcmp(cmd, "setparam") == 0) {
            char* name = next_token(&cursor);
            double val;
            if (!name || next_double(&cursor, &val) != 1) { printf("ERR 用法: setparam <名称> <值>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            auto_tuner_params_t p = *tuner_debug_api_params(&api);
            bool ok = true;
            if      (strcmp(name, "zeta") == 0)          p.zeta = val;
            else if (strcmp(name, "wn") == 0)            p.wn = val;
            else if (strcmp(name, "escAmp") == 0)        p.escAmp = val;
            else if (strcmp(name, "escFreq") == 0)       p.escFreq = val;
            else if (strcmp(name, "escStep") == 0)       p.escStep = val;
            else if (strcmp(name, "hpfTau") == 0)        p.escHPFtau = val;
            else if (strcmp(name, "lpfTau") == 0)        p.escLPFtau = val;
            else if (strcmp(name, "wU") == 0)            p.wU = val;
            else if (strcmp(name, "wDu") == 0)           p.wDu = val;
            else if (strcmp(name, "maxUpdateFrac") == 0) p.maxUpdateFrac = val;
            else if (strcmp(name, "absMinUpdate") == 0)  p.absMinUpdate = val;
            else if (strcmp(name, "zetaMin") == 0)       p.zetaMin = val;
            else if (strcmp(name, "wnMax") == 0)         p.wnMax = val;
            else if (strcmp(name, "oscMax") == 0)        p.oscMax = val;
            else if (strcmp(name, "highSpeedKn") == 0)   p.highSpeedDeactivateKn = val;
            else if (strcmp(name, "windowSec") == 0)     p.windowSec = val;
            else if (strcmp(name, "dt") == 0)            p.dt = val;
            else ok = false;
            if (!ok) { printf("ERR 未知参数名 '%s'，'help' 查看可选名称\n", name); continue; }
            tuner_debug_api_set_params(&api, &p);
            printf("OK 注意：setParams 已复位调参器状态（基线已清空）\n");
            continue;
        }

        /* ---- 层2 单功能 ---- */
        if (strcmp(cmd, "pole") == 0) {
            double v[4] = {0, 0, 0.85, 0.20};
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: pole <K> <T> [zeta wn]\n"); continue; }
            /* 可选参数：省略保持默认；存在但非法则报错（不得静默回落缺省） */
            if (!read_optional(&cursor, &v[2]) || !read_optional(&cursor, &v[3])) { err_bad_number(); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            double Kp, Kd;
            if (tuner_debug_api_pole_placement(&api, v[0], v[1], v[2], v[3], &Kp, &Kd))
                printf("OK Kp=%.6f Kd=%.6f\n", Kp, Kd);
            else
                printf("ERR 极点配置失败（K/T 退化或非有限）\n");
            continue;
        }
        if (strcmp(cmd, "check") == 0) {
            double v[5];
            if (!read_n(&cursor, v, 5)) { printf("ERR 用法: check <K> <T> <Kp> <Kd> <osc>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK pass=%d\n", tuner_debug_api_stability_check(&api, v[0], v[1], v[2], v[3], v[4]) ? 1 : 0);
            continue;
        }
        if (strcmp(cmd, "baseline") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: baseline <K> <T>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK established=%d\n", tuner_debug_api_establish_baseline(&api, v[0], v[1]) ? 1 : 0);
            continue;
        }
        if (strcmp(cmd, "eval") == 0) {
            double v[5];
            if (!read_n(&cursor, v, 5)) { printf("ERR 用法: eval <K> <T> <osc> <driftGate> <forceRebase>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK accepted=%d\n",
                   tuner_debug_api_evaluate_estimate(&api, v[0], v[1], v[2], v[3] != 0.0, v[4] != 0.0) ? 1 : 0);
            continue;
        }

        /* ---- ESC 各环节 ---- */
        if (strcmp(cmd, "dither") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: dither <Kp> <Kd>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            double Kp = v[0], Kd = v[1];
            if (!tuner_debug_api_dither_once(&api, &Kp, &Kd)) {
                printf("ERR 未执行（enabled=0，单环节调试请先 forceenabled 1）\n");
                continue;
            }
            printf("OK Kp=%.6f Kd=%.6f\n", Kp, Kd);
            continue;
        }
        if (strcmp(cmd, "accum") == 0) {
            double v[3] = {0, 0, 1};
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: accum <e_deg> <delta_deg> [oscOk]\n"); continue; }
            if (!read_optional(&cursor, &v[2])) { err_bad_number(); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            if (!tuner_debug_api_accumulate_once(&api, v[0], v[1], v[2] != 0.0)) {
                printf("ERR 样本被丢弃（e/delta 非有限）\n");
                continue;
            }
            printf("OK\n");
            continue;
        }
        if (strcmp(cmd, "step") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: step <Kp> <Kd>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            double Kp = v[0], Kd = v[1];
            if (!tuner_debug_api_esc_step_once(&api, &Kp, &Kd)) {
                printf("ERR 未执行（enabled=0，单环节调试请先 forceenabled 1）\n");
                continue;
            }
            printf("OK Kp=%.6f Kd=%.6f\n", Kp, Kd);
            continue;
        }
        if (strcmp(cmd, "settle") == 0) {
            double v[3] = {1, K_SHIP_DEFAULT, T_SHIP_DEFAULT};
            /* 全可选：缺省 valid=1 + 典型船估计；存在但非法则报错（不得静默翻成回退） */
            if (!read_optional(&cursor, &v[0]) || !read_optional(&cursor, &v[1]) ||
                !read_optional(&cursor, &v[2])) { err_bad_number(); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            const uint64_t accepted0 = tuner_debug_api_snapshot(&api).acceptedWindows;
            if (!tuner_debug_api_settle_window_once(&api, v[0] != 0.0, v[1], v[2])) {
                printf("ERR 未执行（需 enabled、已建基线且窗口非空）\n");
                continue;
            }
            tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
            printf("OK curKp=%.6f curKd=%.6f accepted=%d\n", s.curKp, s.curKd,
                   s.acceptedWindows > accepted0 ? 1 : 0);
            continue;
        }
        if (strcmp(cmd, "clamp") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: clamp <new> <old>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            printf("OK value=%.6f\n", tuner_debug_api_clamp_update(&api, v[0], v[1]));
            continue;
        }

        /* ---- 振荡检测 ---- */
        if (strcmp(cmd, "oscfeed") == 0) {
            double v[1];
            if (!read_n(&cursor, v, 1)) { printf("ERR 用法: oscfeed <e_deg>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_osc_feed(&api, v[0]);
            printf("OK osc=%.4f\n", tuner_debug_api_osc_amplitude(&api));
            continue;
        }
        if (strcmp(cmd, "oscreset") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_osc_reset(&api);
            printf("OK\n");
            continue;
        }

        /* ---- 回退/重锚/生命周期 ---- */
        if (strcmp(cmd, "revert") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            double Kp = 0, Kd = 0;
            tuner_debug_api_revert_to_baseline(&api, &Kp, &Kd);
            printf("OK Kp=%.6f Kd=%.6f\n", Kp, Kd);
            continue;
        }
        if (strcmp(cmd, "rebase") == 0)  {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_rebase_esc(&api);
            printf("OK\n");
            continue;
        }
        if (strcmp(cmd, "suspend") == 0) {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_suspend(&api);
            printf("OK\n");
            continue;
        }
        if (strcmp(cmd, "reset") == 0)   {
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_reset(&api);
            printf("OK\n");
            continue;
        }

        /* ---- 主流程 ---- */
        if (strcmp(cmd, "tick") == 0) {
            double v[11] = {0};
            if (!read_n(&cursor, v, 7)) {
                printf("ERR 用法: tick <ref> <heading> <rudder> <speedKn> <dt> <sKp> <sKd> [exc valid K T]\n");
                continue;
            }
            /* 可选辨识快照（缺省 excited=0 valid=0）；存在但非法则报错 */
            if (!read_optional(&cursor, &v[7]) || !read_optional(&cursor, &v[8]) ||
                !read_optional(&cursor, &v[9]) || !read_optional(&cursor, &v[10])) {
                err_bad_number();
                continue;
            }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_input_t in;
            in.headingRefDeg = v[0]; in.headingDeg = v[1]; in.rudderDeg = v[2];
            in.speedKn = v[3]; in.dt = v[4]; in.schedKp = v[5]; in.schedKd = v[6];
            in.id.excited = (v[7] != 0.0); in.id.valid = (v[8] != 0.0);
            in.id.K = v[9]; in.id.T = v[10];
            gain_command_t g = tuner_debug_api_tick(&api, &in);
            /* valid=false 表示本拍增益被稳定门否决：按协议报拒绝，不得用 OK
             * 前缀把占位值/危险值伪装成"本拍增益"（freezeReason 见 status） */
            if (g.valid)
                printf("OK Kp=%.6f Kd=%.6f valid=1\n", g.Kp, g.Kd);
            else
                printf("ERR 增益无效 freezeReason=%d\n",
                       (int)tuner_debug_api_snapshot(&api).freezeReason);
            continue;
        }

        /* ---- 强制注入（旁路稳定门，仅调试） ---- */
        if (strcmp(cmd, "forcegains") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: forcegains <Kp> <Kd>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_force_gains(&api, v[0], v[1]);
            printf("OK 警告：已旁路稳定门直接写增益\n");
            continue;
        }
        if (strcmp(cmd, "forcebase") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: forcebase <Kp> <Kd>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_force_baseline(&api, v[0], v[1]);
            printf("OK 警告：已旁路极点配置与稳定门直接写基线\n");
            continue;
        }
        if (strcmp(cmd, "forcephase") == 0) {
            double v[1];
            if (!read_n(&cursor, v, 1)) { printf("ERR 用法: forcephase <rad>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_force_esc_phase(&api, v[0]);
            printf("OK\n");
            continue;
        }
        if (strcmp(cmd, "forcegrad") == 0) {
            double v[2];
            if (!read_n(&cursor, v, 2)) { printf("ERR 用法: forcegrad <gKp> <gKd>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_force_gradient(&api, v[0], v[1]);
            printf("OK\n");
            continue;
        }
        if (strcmp(cmd, "forceenabled") == 0) {
            double v[1];
            if (!read_n(&cursor, v, 1)) { printf("ERR 用法: forceenabled <0|1>\n"); continue; }
            if (!at_line_end(&cursor)) { err_extra_args(); continue; }
            tuner_debug_api_force_enabled(&api, v[0] != 0.0);
            printf("OK\n");
            continue;
        }

        printf("ERR 未知命令 '%s'，'help' 查看命令表\n", cmd);
    }
    return 0;
}
