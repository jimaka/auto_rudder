/* xcheck_mmg.c — MMG 内核开环操纵性指标 CLI（交叉验证驱动器）
 *   用法: ar_mmg_xcheck turn35|zigzag10|zigzag20
 *   输出 key=value 行（便于脚本解析）；指标计算口径见 mmg_xcheck.h。
 * 退出码: 0=数值有限并产出指标  2=用法错误  1=数值发散/故障
 */
#include "mmg_xcheck.h"
#include <stdio.h>
#include <string.h>

int main(int argc, char** argv) {
    mmg_params_t p;
    mmg_plant_t pl;
    if (argc < 2) {
        fprintf(stderr, "用法: ar_mmg_xcheck turn35|zigzag10|zigzag20\n");
        return 2;
    }
    mmg_params_kvlcc2(&p);
    mmg_plant_init(&pl, &p, p.u0, p.nps0);

    if (strcmp(argv[1], "turn35") == 0) {
        const mmg_turn_metrics_t m = mmg_xcheck_turn(&pl, 35.0, 600.0);
        printf("advance_m=%.4f\ntactical_m=%.4f\nsteady_diameter_m=%.4f\n"
               "r_prime_steady=%.4f\nu_steady_mps=%.4f\nheading_total_deg=%.2f\n",
               m.advance_m, m.tactical_m, m.steady_diameter_m,
               m.r_prime_steady, m.u_steady_mps, m.heading_total_deg);
        return m.finite ? 0 : 1;
    }
    if (strcmp(argv[1], "zigzag10") == 0 || strcmp(argv[1], "zigzag20") == 0) {
        const double z = argv[1][6] == '1' ? 10.0 : 20.0;
        const mmg_zigzag_metrics_t m = mmg_xcheck_zigzag(&pl, z, 600.0);
        printf("z_deg=%.1f\nfirst_overshoot_deg=%.4f\nsecond_overshoot_deg=%.4f\n"
               "switches=%d\n",
               z, m.first_overshoot_deg, m.second_overshoot_deg, m.switches);
        return m.finite && m.switches >= 3 ? 0 : 1;
    }
    fprintf(stderr, "INVALID: 未知工况 '%s'\n", argv[1]);
    return 2;
}
