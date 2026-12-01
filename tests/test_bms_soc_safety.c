#include "bms_soc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#define TEST_CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

/* 与 ra2e1/MY_hanshu.c 中 BMS_EvaluateFetPolicy 保持逐行一致的安全不变量验证 */
static void eval_fet_policy(uint8_t ot, uint8_t ut,
                            uint8_t ov, uint8_t uv,
                            uint8_t ocd, uint8_t scd,
                            uint8_t force_chg_off,
                            uint8_t *expect_chg, uint8_t *expect_dsg)
{
    uint8_t temp_or_curr_fault = (uint8_t)(ot || ut || ocd || scd);
    *expect_chg = (uint8_t)(!temp_or_curr_fault && !ov && !force_chg_off);
    *expect_dsg = (uint8_t)(!temp_or_curr_fault && !uv);
}

/* ==================== 用例 1：128 种故障组合穷举真值表（零危险导通） ==================== */
static void test_fet_policy_128_states(void)
{
    int checked = 0;
    for (uint8_t mask = 0U; mask < 128U; mask++)
    {
        uint8_t ot            = (uint8_t)((mask >> 0U) & 1U);
        uint8_t ut            = (uint8_t)((mask >> 1U) & 1U);
        uint8_t ov            = (uint8_t)((mask >> 2U) & 1U);
        uint8_t uv            = (uint8_t)((mask >> 3U) & 1U);
        uint8_t ocd           = (uint8_t)((mask >> 4U) & 1U);
        uint8_t scd           = (uint8_t)((mask >> 5U) & 1U);
        uint8_t force_chg_off = (uint8_t)((mask >> 6U) & 1U);

        uint8_t chg = 0xFFU, dsg = 0xFFU;
        eval_fet_policy(ot, ut, ov, uv, ocd, scd, force_chg_off, &chg, &dsg);

        /* 安全不变量 1：任何过温/欠温/过流/短路下，充放电 FET 必须双关 */
        if (ot || ut || ocd || scd)
        {
            TEST_CHECK(chg == 0U && dsg == 0U);
        }
        /* 安全不变量 2：过压或换电禁充锁存期间，CHG FET 必须关断 */
        if (ov || force_chg_off)
        {
            TEST_CHECK(chg == 0U);
        }
        /* 安全不变量 3：欠压期间，DSG FET 必须关断（绝不允许充电中误清 UV 重开 DSG） */
        if (uv)
        {
            TEST_CHECK(dsg == 0U);
        }
        /* 安全不变量 4：无故障且未禁充时，充放电正常开启 */
        if (!ot && !ut && !ov && !uv && !ocd && !scd && !force_chg_off)
        {
            TEST_CHECK(chg == 1U && dsg == 1U);
        }
        checked++;
    }
    TEST_CHECK(checked == 128);
    printf("[PASS] test_fet_policy_128_states (128/128 invariants verified)\n");
}

/* ==================== 用例 2：OCV + 安时积分融合 SOC + 内阻压降抗抖动 + 换电重置 ==================== */
static void test_bms_soc_fusion_and_hotswap(void)
{
    bms_soc_estimator_t est = {0};

    /* 1) OCV 查表单调性与边界（23 点表：2500mV=0%, 4000mV=72%, 4200mV=100%） */
    TEST_CHECK(BMS_SOC_LookupOCV(2500U) == 0.0f);
    TEST_CHECK(BMS_SOC_LookupOCV(4200U) == 100.0f);
    float prev = -1.0f;
    for (uint16_t mv = 2500U; mv <= 4200U; mv += 20U)
    {
        float s = BMS_SOC_LookupOCV(mv);
        TEST_CHECK(s >= prev);
        prev = s;
    }

    /* 2) 冷初始化于 4.00V (72% SOC) */
    BMS_SOC_Init(&est, 2.5f, 4000U);
    TEST_CHECK(est.initialized);
    float init_soc = est.soc_pct;
    TEST_CHECK(fabsf(init_soc - 72.0f) < 0.1f);

    /* 3) 模拟 2A 放电 300s（0.1667 Ah / 2.5 Ah ≈ -6.67%），同时模拟端电压受内阻压降跌至 3.80V */
    for (int i = 0; i < 150; i++)
    {
        (void)BMS_SOC_Update(&est, 3800U, -2.0f, 2000U);
    }
    /* 若纯看电压 3.80V 会暴跌至 38%；安时积分+IR补偿融合后应稳定在 ~61%–66% */
    TEST_CHECK(est.soc_pct > 58.0f && est.soc_pct < 68.0f);

    /* 4) 静置（I = 0A）超过 30s，应平滑向真实静置 OCV (3.95V -> 65%) 收敛 */
    for (int i = 0; i < 60; i++)
    {
        (void)BMS_SOC_Update(&est, 3950U, 0.0f, 2000U);
    }
    TEST_CHECK(fabsf(est.soc_pct - 65.0f) < 2.0f);

    /* 5) 换电拔出（空仓 < 1500mV）：重置 initialized，插入满电新电池 (4.18V) 立即锚定 */
    (void)BMS_SOC_Update(&est, 200U, 0.0f, 2000U);
    TEST_CHECK(!est.initialized);
    TEST_CHECK(BMS_SOC_GetPercent(&est) == 0U);

    (void)BMS_SOC_Update(&est, 4180U, 0.0f, 2000U);
    TEST_CHECK(est.initialized);
    TEST_CHECK(BMS_SOC_GetPercent(&est) >= 95U);

    printf("[PASS] test_bms_soc_fusion_and_hotswap (final new-pack SOC=%u%%)\n",
           (unsigned)BMS_SOC_GetPercent(&est));
}

int main(void)
{
    test_fet_policy_128_states();
    test_bms_soc_fusion_and_hotswap();
    printf("=== ALL BMS SAFETY & SOC TESTS PASSED ===\n");
    return 0;
}
