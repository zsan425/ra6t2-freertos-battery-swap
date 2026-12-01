#include "MY_hanshu.h"
#include "BQ76920.h"
#include "BQ76920_Reg.h"
#include "Delay.h"
#include "LED.h"
#include "hal_data.h"         
#include <math.h>
#include "debug_uart.h"

// 阈值定义
#define OV_THRESHOLD_mV         4195
#define OV_RECOVERY_mV          4100
#define UV_THRESHOLD_mV         2515
#define UV_RECOVERY_mV          3000
#define OT_THRESHOLD_C          60.0f
#define OT_RECOVERY_C           55.0f
#define UT_THRESHOLD_C         -10.0f
#define UT_RECOVERY_C          -5.0f
#define CHARGE_CURRENT_TH_A     0.05f
#define DISCHARGE_CURRENT_TH_A  0.05f
#define ZERO_CURRENT_TH_A       0.005f
#define OV_HARD_LIMIT_mV        4230
#define VD_BALANCE_ON_mV        25     /* 均衡开启压差阈值（抗采样噪声） */
#define VD_BALANCE_OFF_mV       10     /* 均衡关闭滞回阈值（防反复抖动） */
#define VD_BALANCE_MIN_V_mV     3900   /* 仅高电压段开启被动均衡 */

/* ---------- 手动干预 ---------- */
void Manual_Intervention(const char *reason)
{
    uint8_t reg_err = 0;
    (void)BQ76920_ControlFET(DSG_OFF, &reg_err);
    (void)BQ76920_ControlFET(CHG_OFF, &reg_err);
    LED6_ON();                     // 故障灯
    Serial_Printf("FATAL: %s, need manual reset!\r\n", reason);
    while (1);
}

/* ---------- 过压检测（首次触发） ---------- */
uint8_t OV_State_Function(uint8_t *OV_Flag) {
    if (*OV_Flag == 1) return 0;

    uint8_t reg_error = 0;
    uint16_t voltages[5];
    if (VCC_BAT_ALL_MV(voltages, &reg_error) != 0) {
        Serial_Printf("OV_State: read voltage failed, reg 0x%02X\r\n", reg_error);
        Manual_Intervention("OV_State_Function: voltage read error");
    }

    for (int i = 0; i < 5; i++) {
        if (voltages[i] > OV_THRESHOLD_mV) {
            *OV_Flag = 1;
            if (BQ76920_ControlFET(CHG_OFF, &reg_error) != 0) {
                Serial_Printf("OV_State: CHG_OFF failed, reg 0x%02X\r\n", reg_error);
                Manual_Intervention("OV_State_Function: CHG_OFF failed");
            }
            break;
        }
    }
    return 0;
}

/* ---------- 欠压检测 ---------- */
uint8_t UV_State_Function(uint8_t *UV_Flag) {
    if (*UV_Flag == 1) return 0;

    uint8_t reg_error = 0;
    uint16_t voltages[5];
    if (VCC_BAT_ALL_MV(voltages, &reg_error) != 0) {
        Serial_Printf("UV_State: read voltage failed, reg 0x%02X\r\n", reg_error);
        Manual_Intervention("UV_State_Function: voltage read error");
    }

    for (int i = 0; i < 5; i++) {
        // 空电池（电压 < 1500mV）直接跳过，不触发欠压
        if (voltages[i] < 1500) {
            continue;
        }
        // 有效电池检测欠压
        if (voltages[i] < UV_THRESHOLD_mV) {
            *UV_Flag = 1;
            if (BQ76920_ControlFET(DSG_OFF, &reg_error) != 0) {
                Serial_Printf("UV_State: DSG_OFF failed, reg 0x%02X\r\n", reg_error);
                Manual_Intervention("UV_State_Function: DSG_OFF failed");
            }
            break;
        }
    }
    return 0;
}

/* ---------- 过温检测 ---------- */
uint8_t OT_State_Function(uint8_t *OT_Flag) {
    if (*OT_Flag == 1) return 0;

    uint8_t reg_error = 0;
    float temperature;
    if (TemperaTure_TS1(&temperature, &reg_error) != 0) {
        Serial_Printf("OT_State: read temp failed, err 0x%02X\r\n", reg_error);
        Manual_Intervention("OT_State_Function: read temperature failed");
    }

    if (temperature > OT_THRESHOLD_C) {
        *OT_Flag = 1;
        if (BQ76920_ControlFET(DSG_OFF, &reg_error) != 0)
            Manual_Intervention("OT_State: DSG_OFF failed");
        if (BQ76920_ControlFET(CHG_OFF, &reg_error) != 0)
            Manual_Intervention("OT_State: CHG_OFF failed");
    }
    return 0;
}

/* ---------- 欠温检测 ---------- */
uint8_t UT_State_Function(uint8_t *UT_Flag) {
    if (*UT_Flag == 1) return 0;

    uint8_t reg_error = 0;
    float temperature;
    if (TemperaTure_TS1(&temperature, &reg_error) != 0) {
        Serial_Printf("UT_State: read temp failed, err 0x%02X\r\n", reg_error);
        Manual_Intervention("UT_State_Function: read temperature failed");
    }

    if (temperature < UT_THRESHOLD_C) {
        *UT_Flag = 1;
        if (BQ76920_ControlFET(DSG_OFF, &reg_error) != 0)
            Manual_Intervention("UT_State: DSG_OFF failed");
        if (BQ76920_ControlFET(CHG_OFF, &reg_error) != 0)
            Manual_Intervention("UT_State: CHG_OFF failed");
    }
    return 0;
}

/* ---------- 充电状态检测 ---------- */
uint8_t CHG_State_Function(uint8_t *CHG_Flag, float *CC_A) {
    if (*CHG_Flag == 1) return 0;
    if (*CC_A > CHARGE_CURRENT_TH_A) {
        *CHG_Flag = 1;
    }
    return 0;
}

/* ---------- 放电状态检测 ---------- */
uint8_t DSG_State_Function(uint8_t *DSG_Flag, float *CC_A) {
    if (*DSG_Flag == 1) return 0;
    if (*CC_A < -DISCHARGE_CURRENT_TH_A) {
        *DSG_Flag = 1;
    }
    return 0;
}

/* ---------- 过压恢复检测 ---------- */
uint8_t OV_State_Check_Function(uint8_t *OV_Flag) {
    if (*OV_Flag == 0) return 0;

    uint8_t reg_error = 0;
    uint16_t voltages[5];
    if (VCC_BAT_ALL_MV(voltages, &reg_error) != 0) {
        Serial_Printf("OV_Check: read voltage failed\r\n");
        Manual_Intervention("OV_State_Check_Function: voltage read error");
    }

    uint8_t all_recovered = 1;
    for (int i = 0; i < 5; i++) {
        if (voltages[i] > OV_RECOVERY_mV) {
            all_recovered = 0;
            break;
        }
    }

    if (all_recovered) {
        *OV_Flag = 0;
        if (ClearSysStatBit(1 << 2, &reg_error) != 0) {
            Serial_Printf("OV_Check: clear OV bit failed\r\n");
            Manual_Intervention("OV_State_Check_Function: clear OV bit failed");
        }
    }
    return 0;
}

/* ---------- 欠压恢复检测 ---------- */
uint8_t UV_State_Check_Function(uint8_t *UV_Flag) {
    if (*UV_Flag == 0) return 0;

    uint8_t reg_error = 0;
    uint16_t voltages[5];
    if (VCC_BAT_ALL_MV(voltages, &reg_error) != 0) {
        Serial_Printf("UV_Check: read voltage failed\r\n");
        Manual_Intervention("UV_State_Check_Function: voltage read error");
    }

    uint8_t all_recovered = 1;
    for (int i = 0; i < 5; i++) {
        // 空电池跳过恢复判断
        if (voltages[i] < 1500) {
            continue;
        }
        if (voltages[i] < UV_RECOVERY_mV) {
            all_recovered = 0;
            break;
        }
    }

    if (all_recovered) {
        *UV_Flag = 0;
        if (ClearSysStatBit(1 << 3, &reg_error) != 0) {
            Serial_Printf("UV_Check: clear UV bit failed\r\n");
            Manual_Intervention("UV_State_Check_Function: clear UV bit failed");
        }
    }
    return 0;
}

/* ---------- 过温恢复检测 ---------- */
uint8_t OT_State_Check_Function(uint8_t *OT_Flag) {
    if (*OT_Flag == 0) return 0;

    uint8_t reg_error = 0;
    float temperature;
    if (TemperaTure_TS1(&temperature, &reg_error) != 0) {
        Serial_Printf("OT_Check: read temp failed\r\n");
        Manual_Intervention("OT_State_Check_Function: read temperature failed");
    }

    if (temperature <= OT_RECOVERY_C) {
        *OT_Flag = 0;
    }
    return 0;
}

/* ---------- 欠温恢复检测 ---------- */
uint8_t UT_State_Check_Function(uint8_t *UT_Flag) {
    if (*UT_Flag == 0) return 0;

    uint8_t reg_error = 0;
    float temperature;
    if (TemperaTure_TS1(&temperature, &reg_error) != 0) {
        Serial_Printf("UT_Check: read temp failed\r\n");
        Manual_Intervention("UT_State_Check_Function: read temperature failed");
    }

    if (temperature >= UT_RECOVERY_C) {
        *UT_Flag = 0;
    }
    return 0;
}

/* ---------- 充电状态清除 ---------- */
uint8_t CHG_State_Clear_Function(uint8_t *CHG_Flag, float *CC_A) {
    if (*CHG_Flag == 0) return 0;
    if (*CC_A <= ZERO_CURRENT_TH_A) {
        *CHG_Flag = 0;
    }
    return 0;
}

/* ---------- 放电状态清除 ---------- */
uint8_t DSG_State_Clear_Function(uint8_t *DSG_Flag, float *CC_A) {
    if (*DSG_Flag == 0) return 0;
    if (*CC_A >= -ZERO_CURRENT_TH_A) {
        *DSG_Flag = 0;
    }
    return 0;
}

extern uint8_t OCD_Flag;
extern uint8_t SCD_Flag;
extern uint8_t g_force_chg_off;

/* ---------- 纯布尔安全不变量裁决（覆盖全部 128 组合，无死循环砖机风险） ----------
 *  充电允许条件：无 OT / UT / OV / OCD / SCD 且未被换电指令(0x05)锁存禁充
 *  放电允许条件：无 OT / UT / UV / OCD / SCD
 */
void BMS_EvaluateFetPolicy(uint8_t ot, uint8_t ut,
                           uint8_t ov, uint8_t uv,
                           uint8_t ocd, uint8_t scd,
                           uint8_t force_chg_off,
                           uint8_t *expect_chg, uint8_t *expect_dsg)
{
    uint8_t temp_or_curr_fault = (uint8_t)(ot || ut || ocd || scd);
    if (expect_chg != NULL)
    {
        *expect_chg = (uint8_t)(!temp_or_curr_fault && !ov && !force_chg_off);
    }
    if (expect_dsg != NULL)
    {
        *expect_dsg = (uint8_t)(!temp_or_curr_fault && !uv);
    }
}

/* ---------- 综合 MOS 控制逻辑 ---------- */
uint8_t Flag_State_Function(uint8_t *OV_Flag, uint8_t *UV_Flag,
                            uint8_t *OT_Flag, uint8_t *UT_Flag,
                            uint8_t *CHG_Flag, uint8_t *DSG_Flag) {
    (void)CHG_Flag;
    (void)DSG_Flag;
    uint8_t reg_error = 0;

    // 硬保护：最高电压限制（单芯超 4230mV 立即拉断 CHG/DSG，不阻塞主循环以便上报 RA6T2）
    uint16_t cell_voltages[5];
    if (VCC_BAT_ALL_MV(cell_voltages, &reg_error) != 0) {
        Serial_Printf("Failed to read all cell voltages, fail-safe FET OFF\r\n");
        (void)BQ76920_ControlFET(CHG_OFF, &reg_error);
        (void)BQ76920_ControlFET(DSG_OFF, &reg_error);
        return 1;
    }
    for (int i = 0; i < 5; i++) {
        if (cell_voltages[i] > OV_HARD_LIMIT_mV) {
            Serial_Printf("CRITICAL: Cell%d voltage = %u mV > %d mV\r\n",
                          i+1, cell_voltages[i], OV_HARD_LIMIT_mV);
            *OV_Flag = 1;
            (void)BQ76920_ControlFET(CHG_OFF, &reg_error);
            (void)BQ76920_ControlFET(DSG_OFF, &reg_error);
            return 1;
        }
    }

    uint8_t expect_chg = 0, expect_dsg = 0;
    BMS_EvaluateFetPolicy(*OT_Flag, *UT_Flag, *OV_Flag, *UV_Flag,
                          OCD_Flag, SCD_Flag, g_force_chg_off,
                          &expect_chg, &expect_dsg);

    // 仅在对应故障标志已由恢复函数确认解除时，才清除硬件 OV/UV 锁存位
    uint8_t sys_stat = 0;
    uint8_t clear_mask = 0;
    if (status_reg(&sys_stat, &reg_error) == 0) {
        if (expect_chg && (*OV_Flag == 0) && (sys_stat & (1U << 2)))
            clear_mask |= (uint8_t)(1U << 2);
        if (expect_dsg && (*UV_Flag == 0) && (sys_stat & (1U << 3)))
            clear_mask |= (uint8_t)(1U << 3);
        if (clear_mask) {
            ClearSysStatBit(clear_mask, &reg_error);
            Delay_ms(2);
        }
    }

    // 执行 MOS 控制（优先关断，失败仅报错不砖机以维持与 RA6T2 的故障上报通道）
    if (expect_chg) {
        (void)BQ76920_ControlFET(CHG_ON, &reg_error);
    } else {
        (void)BQ76920_ControlFET(CHG_OFF, &reg_error);
    }
    if (expect_dsg) {
        (void)BQ76920_ControlFET(DSG_ON, &reg_error);
    } else {
        (void)BQ76920_ControlFET(DSG_OFF, &reg_error);
    }

    return 0;
}

/* ---------- 被动均衡控制（25mV/10mV 滞回 + 奇偶分组 + CELLBAL1 整掩码原子写防相邻同时导通） ---------- */
uint8_t VD_Open_Function(uint8_t *CHG_Flag) {
    static uint8_t s_bal_active[5] = {0};
    uint8_t  reg_error = 0;
    uint16_t voltages[5];

    if (*CHG_Flag == 0) {
        (void)BQ76920_WriteReg(BQ76920_CELLBAL1, 0x00);
        for (int i = 0; i < 5; i++) s_bal_active[i] = 0;
        LED1_OFF(); LED2_OFF(); LED3_OFF(); LED4_OFF(); LED5_OFF();
        return 0;
    }

    if (VCC_BAT_ALL_MV(voltages, &reg_error) != 0) {
        Serial_Printf("VD_Open: read voltage failed\r\n");
        return 1;
    }

    /* 仅统计有效在位电芯（>= 1500mV）的均值，防止空仓拉低均值导致满仓电芯误持续泄放 */
    uint32_t sum = 0;
    uint8_t  present_cnt = 0;
    for (int i = 0; i < 5; i++) {
        if (voltages[i] >= 1500U) {
            sum += voltages[i];
            present_cnt++;
        }
    }
    if (present_cnt < 2U) {
        (void)BQ76920_WriteReg(BQ76920_CELLBAL1, 0x00);
        for (int i = 0; i < 5; i++) s_bal_active[i] = 0;
        LED1_OFF(); LED2_OFF(); LED3_OFF(); LED4_OFF(); LED5_OFF();
        return 0;
    }
    uint16_t avg = (uint16_t)(sum / present_cnt);

    for (int i = 0; i < 5; i++) {
        if (voltages[i] < VD_BALANCE_MIN_V_mV) {
            s_bal_active[i] = 0;
        } else if (s_bal_active[i]) {
            if (voltages[i] <= avg + VD_BALANCE_OFF_mV) s_bal_active[i] = 0;
        } else {
            if (voltages[i] >= avg + VD_BALANCE_ON_mV)  s_bal_active[i] = 1;
        }
    }

    uint8_t countA = (uint8_t)(s_bal_active[0] + s_bal_active[2] + s_bal_active[4]);
    uint8_t countB = (uint8_t)(s_bal_active[1] + s_bal_active[3]);
    uint8_t enableGroupA = (countA >= countB) ? 1U : 0U;

    /* 整掩码一次性写入 CELLBAL1，消除奇偶切换瞬间相邻 MOS 同时导通风险 */
    uint8_t bal_mask = 0U;
    LED1_OFF(); LED2_OFF(); LED3_OFF(); LED4_OFF(); LED5_OFF();

    for (uint8_t i = 0; i < 5; i++) {
        uint8_t is_odd = ((i % 2U) == 0U) ? 1U : 0U;
        if (s_bal_active[i] && (is_odd == enableGroupA)) {
            bal_mask |= (uint8_t)(1U << i);
            switch (i + 1U) {
                case 1: LED1_ON(); break;
                case 2: LED2_ON(); break;
                case 3: LED3_ON(); break;
                case 4: LED4_ON(); break;
                case 5: LED5_ON(); break;
                default: break;
            }
        }
    }
    (void)BQ76920_WriteReg(BQ76920_CELLBAL1, bal_mask);
    return 0;
}
