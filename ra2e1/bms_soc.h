#ifndef __BMS_SOC_H__
#define __BMS_SOC_H__

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 *  OCV 静置校准 + BQ76920 安时积分（Coulomb Counting）互补融合 SOC 估算器
 *  - 带载充放电时：以安时积分为主，避免内阻压降导致的电压法 SOC 跳变
 *  - 静置（|I| < 0.05A 持续 >= 30s）时：自动向 OCV 查表平滑收敛，消除积分漂移
 * ============================================================================ */
typedef struct {
    float    soc_pct;              /* 当前融合 SOC (0.0 ~ 100.0 %) */
    float    ocv_soc_pct;          /* 电压查表参考 SOC (0.0 ~ 100.0 %) */
    float    nominal_cap_ah;       /* 电芯额定容量 (Ah, 如 2.5Ah 18650) */
    uint32_t rest_ms;              /* 连续静置时长 (ms) */
    float    acc_discharge_ah;     /* 累计放电安时（用于估算等效循环次数/SOH） */
    bool     initialized;
} bms_soc_estimator_t;

void    BMS_SOC_Init(bms_soc_estimator_t *est, float nominal_cap_ah, uint16_t init_cell_mv);
float   BMS_SOC_LookupOCV(uint16_t cell_mv);
float   BMS_SOC_Update(bms_soc_estimator_t *est, uint16_t cell_mv, float current_a, uint32_t dt_ms);
uint8_t BMS_SOC_GetPercent(const bms_soc_estimator_t *est);

#endif /* __BMS_SOC_H__ */
