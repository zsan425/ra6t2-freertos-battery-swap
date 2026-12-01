#include "bms_soc.h"
#include <stddef.h>

/* 统一 23 点 OCV-SOC 查表（与 RA6T2 端 soc_lookup.h 完全一致，消除双板口径矛盾） */
typedef struct {
    uint16_t mv;
    float    soc;
} ocv_point_t;

static const ocv_point_t s_ocv_table[] = {
    { 2500U,   0.0f }, { 3200U,   1.0f }, { 3400U,   3.0f }, { 3500U,   5.0f },
    { 3550U,   7.0f }, { 3600U,  10.0f }, { 3650U,  15.0f }, { 3700U,  22.0f },
    { 3750U,  30.0f }, { 3800U,  38.0f }, { 3850U,  46.0f }, { 3900U,  55.0f },
    { 3950U,  65.0f }, { 4000U,  72.0f }, { 4020U,  76.0f }, { 4040U,  79.0f },
    { 4060U,  82.0f }, { 4080U,  85.0f }, { 4100U,  88.0f }, { 4120U,  91.0f },
    { 4140U,  94.0f }, { 4170U,  97.0f }, { 4200U, 100.0f }
};

#define OCV_TABLE_LEN       (sizeof(s_ocv_table) / sizeof(s_ocv_table[0]))
#define SLOT_EMPTY_MV       (1500U)    /* 低于 1500mV 判定空仓（换电拔出） */
#define CELL_R0_MOHM        (40.0f)    /* 典型 18650 内阻 40mΩ，用于带载 IR 压降补偿 */
#define REST_CURRENT_A      (0.05f)    /* |I| < 50mA 判定为静置 */
#define REST_CALIB_MS       (30000UL)  /* 连续静置 30s 启动 OCV 校准 */
#define REST_ALPHA          (0.05f)    /* 静置时 OCV 收敛系数 */
#define LOAD_ALPHA          (0.002f)   /* 带载时微弱跟踪系数，防长期漂移 */

static float clamp_soc(float v)
{
    if (v < 0.0f)   return 0.0f;
    if (v > 100.0f) return 100.0f;
    return v;
}

float BMS_SOC_LookupOCV(uint16_t cell_mv)
{
    if (cell_mv <= s_ocv_table[0].mv)
    {
        return s_ocv_table[0].soc;
    }
    if (cell_mv >= s_ocv_table[OCV_TABLE_LEN - 1U].mv)
    {
        return s_ocv_table[OCV_TABLE_LEN - 1U].soc;
    }

    for (size_t i = 0U; i < (OCV_TABLE_LEN - 1U); i++)
    {
        if ((cell_mv >= s_ocv_table[i].mv) && (cell_mv <= s_ocv_table[i + 1U].mv))
        {
            float ratio = (float)(cell_mv - s_ocv_table[i].mv) /
                          (float)(s_ocv_table[i + 1U].mv - s_ocv_table[i].mv);
            return s_ocv_table[i].soc + ratio * (s_ocv_table[i + 1U].soc - s_ocv_table[i].soc);
        }
    }
    return 0.0f;
}

void BMS_SOC_Init(bms_soc_estimator_t *est, float nominal_cap_ah, uint16_t init_cell_mv)
{
    if (est == NULL) return;
    est->nominal_cap_ah   = (nominal_cap_ah > 0.1f) ? nominal_cap_ah : 2.5f;
    est->ocv_soc_pct      = BMS_SOC_LookupOCV(init_cell_mv);
    est->soc_pct          = est->ocv_soc_pct;
    est->rest_ms          = 0UL;
    est->acc_discharge_ah = 0.0f;
    est->initialized      = true;
}

float BMS_SOC_Update(bms_soc_estimator_t *est, uint16_t cell_mv, float current_a, uint32_t dt_ms)
{
    if (est == NULL) return 0.0f;

    /* 换电拔插检测：空仓立即复位估算器，防止新插入电池继承上一块电池的历史 SOC */
    if (cell_mv < SLOT_EMPTY_MV)
    {
        est->initialized = false;
        est->soc_pct     = 0.0f;
        est->ocv_soc_pct = 0.0f;
        est->rest_ms     = 0UL;
        return 0.0f;
    }

    if (!est->initialized)
    {
        BMS_SOC_Init(est, 2.5f, cell_mv);
        return est->soc_pct;
    }

    /* 1) 安时积分（规定充电电流为正、放电电流为负） */
    float dt_h      = (float)dt_ms / 3600000.0f;
    float delta_ah  = current_a * dt_h;
    float delta_pct = (delta_ah / est->nominal_cap_ah) * 100.0f;
    est->soc_pct    = clamp_soc(est->soc_pct + delta_pct);

    if (delta_ah < 0.0f)
    {
        est->acc_discharge_ah += (-delta_ah);
    }

    /* 2) 一阶内阻压降补偿 V_ocv ≈ V_term - I * R0 + OCV 静置校准 */
    float ocv_est_mv = (float)cell_mv - (current_a * CELL_R0_MOHM);
    if (ocv_est_mv < 0.0f)    ocv_est_mv = 0.0f;
    if (ocv_est_mv > 5000.0f) ocv_est_mv = 5000.0f;
    est->ocv_soc_pct = BMS_SOC_LookupOCV((uint16_t)ocv_est_mv);

    float abs_i = (current_a >= 0.0f) ? current_a : -current_a;
    if (abs_i < REST_CURRENT_A)
    {
        est->rest_ms += dt_ms;
        if (est->rest_ms >= REST_CALIB_MS)
        {
            est->soc_pct = clamp_soc((1.0f - REST_ALPHA) * est->soc_pct + REST_ALPHA * est->ocv_soc_pct);
        }
    }
    else
    {
        est->rest_ms = 0UL;
        est->soc_pct = clamp_soc((1.0f - LOAD_ALPHA) * est->soc_pct + LOAD_ALPHA * est->ocv_soc_pct);
    }

    return est->soc_pct;
}

uint8_t BMS_SOC_GetPercent(const bms_soc_estimator_t *est)
{
    if (est == NULL) return 0U;
    return (uint8_t)(clamp_soc(est->soc_pct) + 0.5f);
}
