#ifndef __MY_HANSHU_H
#define __MY_HANSHU_H

#include <stdint.h>

// ---------- 异常检测与保护 ----------
uint8_t OV_State_Function(uint8_t *OV_Flag);    // 过压检测
uint8_t UV_State_Function(uint8_t *UV_Flag);    // 欠压检测
uint8_t OT_State_Function(uint8_t *OT_Flag);    // 过温检测
uint8_t UT_State_Function(uint8_t *UT_Flag);    // 欠温检测

// ---------- 充放电状态检测 ----------
uint8_t CHG_State_Function(uint8_t *CHG_Flag, float *CC_A);
uint8_t DSG_State_Function(uint8_t *DSG_Flag, float *CC_A);

// ---------- 异常恢复检测 ----------
uint8_t OV_State_Check_Function(uint8_t *OV_Flag);
uint8_t UV_State_Check_Function(uint8_t *UV_Flag);
uint8_t OT_State_Check_Function(uint8_t *OT_Flag);
uint8_t UT_State_Check_Function(uint8_t *UT_Flag);

// ---------- 状态清除 ----------
uint8_t CHG_State_Clear_Function(uint8_t *CHG_Flag, float *CC_A);
uint8_t DSG_State_Clear_Function(uint8_t *DSG_Flag, float *CC_A);

// ---------- 纯函数安全不变量裁决（支持主机 128 状态真值表穷举测试） ----------
void BMS_EvaluateFetPolicy(uint8_t ot, uint8_t ut,
                           uint8_t ov, uint8_t uv,
                           uint8_t ocd, uint8_t scd,
                           uint8_t force_chg_off,
                           uint8_t *expect_chg, uint8_t *expect_dsg);

// ---------- 综合 FET 控制 ----------
uint8_t Flag_State_Function(uint8_t *OV_Flag, uint8_t *UV_Flag,
                            uint8_t *OT_Flag, uint8_t *UT_Flag,
                            uint8_t *CHG_Flag, uint8_t *DSG_Flag);

// ---------- 被动均衡控制 ----------
uint8_t VD_Open_Function(uint8_t *CHG_Flag);

// ---------- 手动干预 ----------
void Manual_Intervention(const char *reason);

#endif /* __MY_HANSHU_H */
