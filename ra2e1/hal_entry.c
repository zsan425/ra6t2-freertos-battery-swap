#include "hal_data.h"
#include "LED.h"
#include "MyI2C.h"
#include "BQ76920.h"
#include "BQ76920_Reg.h"
#include "MY_hanshu.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "comm.h"
#include "debug_uart.h"
#include "bms_soc.h"
#define TXD_PIN   BSP_IO_PORT_01_PIN_01



/* ========== 全局变量 ========== */
uint8_t OV_Flag         = 0;
uint8_t UV_Flag         = 0;
uint8_t OT_Flag         = 0;
uint8_t UT_Flag         = 0;
uint8_t OCD_Flag        = 0;
uint8_t SCD_Flag        = 0;
uint8_t CHG_Flag        = 0;
uint8_t DSG_Flag        = 0;
uint8_t g_force_chg_off = 0;   /* RA6T2 换电期间通过 0x05 锁存禁充，0x06 释放 */
float g_current = 0.0f;
static bms_soc_estimator_t s_cell_soc[5];

/* ========== 前向声明 ========== */
static uint8_t Poll_SYS_STAT(void);


static void delay_ms(uint32_t ms) {
    R_BSP_SoftwareDelay(ms, BSP_DELAY_UNITS_MILLISECONDS);
}

/* ---------- 系统状态轮询（忽略 SCD/OCD） ---------- */
static uint8_t Poll_SYS_STAT(void) {
    uint8_t reg_error = 0;
    uint8_t sys_stat = 0;
    uint8_t status;

    status = status_reg(&sys_stat, &reg_error);
    if (status != 0) {
        Serial_Printf("Poll_SYS_STAT: status_reg failed\r\n");
        return 1;
    }
    if (sys_stat == 0) return 0;

    // 电流数据就绪：读完必须向硬件写 1 清零 CC_READY (W1C)，避免永久粘滞
    if (sys_stat & (1U << 7)) {
        float current = 0;
        status = CC_A(&current, &reg_error);
        if (status == 0) g_current = current;
        else Serial_Printf("CC_A read error\r\n");
        (void)ClearSysStatBit((uint8_t)(1U << 7), &reg_error);
        sys_stat &= (uint8_t)(~(1U << 7));
    }
    if (sys_stat == 0) return 0;

    // 内部故障：仅重初始化 AFE，不盲目打开 FET，交由主循环 Flag_State_Function 按安全不变量裁决
    if (sys_stat & (1U << 5)) {
        Serial_Printf("DEVICE_XREADY fault detected\r\n");
        status = BQ76920_Init_NoFET_NoCC(&reg_error);
        if (status != 0) Manual_Intervention("DEVICE_XREADY init fail");
        (void)BQ76920_WriteReg(BQ76920_SYS_STAT, 0xFF);
        delay_ms(300);
        uint8_t new_stat = 0;
        (void)BQ76920_ReadReg(BQ76920_SYS_STAT, &new_stat);
        if (new_stat != 0) Manual_Intervention("DEVICE_XREADY persistent");
        status = BQ76920_Init(&reg_error);
        if (status != 0) Manual_Intervention("DEVICE_XREADY reinit fail");
        return 0;
    }

    // ALERT 引脚触发：同样交由 Flag_State_Function 统一裁决 FET
    if (sys_stat & (1U << 4)) {
        Serial_Printf("OVRD_ALERT fault detected\r\n");
        status = BQ76920_Init_NoFET_NoCC(&reg_error);
        if (status != 0) Manual_Intervention("OVRD_ALERT init fail");
        (void)BQ76920_WriteReg(BQ76920_SYS_STAT, 0xFF);
        delay_ms(300);
        uint8_t new_stat = 0;
        (void)BQ76920_ReadReg(BQ76920_SYS_STAT, &new_stat);
        if (new_stat != 0) Manual_Intervention("OVRD_ALERT persistent");
        status = BQ76920_Init(&reg_error);
        if (status != 0) Manual_Intervention("OVRD_ALERT reinit fail");
        return 0;
    }

    // 硬件过压 / 欠压 / 放电过流 (OCD) / 短路 (SCD) 锁存上报
    if (sys_stat & (1U << 3)) UV_Flag  = 1;
    if (sys_stat & (1U << 2)) OV_Flag  = 1;
    if (sys_stat & (1U << 1)) SCD_Flag = 1;
    if (sys_stat & (1U << 0)) OCD_Flag = 1;

    return 0;
}

/* ========== 主程序 ========== */
void hal_entry(void)
{
    // 1. 关闭独立看门狗
        volatile uint32_t *iwdt_cr = (volatile uint32_t *)0x4001B000;
        *iwdt_cr = 0;
        // 2. 初始化硬件
        MyI2C_Init();
        COMM_Init();                     //  初始化板间通信 (SCI1)
        Debug_UART_Init();
        LED_Init();
        LED1_ON();
        Serial_Printf("BMS Start\r\n");
        delay_ms(50);
        // 3. BQ76920 初始化（保持原样）
        uint8_t reg_error = 0;
        uint8_t status = BQ76920_Init(&reg_error);
        if (status != 0) {
            Serial_Printf("Init FAIL\r\n");
            while(1) { LED1_OFF(); delay_ms(200); LED1_ON();  delay_ms(200); }
        }
        Serial_Printf("Init OK\r\n");
        // 4. 开启充电/放电 FET
        if (BQ76920_ControlFET(CHG_ON, &reg_error) != 0 ||
            BQ76920_ControlFET(DSG_ON, &reg_error) != 0) {
            Serial_Printf("Enable FETs failed\r\n");
        } else {
            Serial_Printf("FETs ON\r\n");
        }
        // 5. 主循环
        uint8_t loop_counter = 0;
        #define PRINT_INTERVAL 20   // 约每 2 秒打印一次
              while (1) {
            // 系统状态检查
            Poll_SYS_STAT();
            // 异常检测
            OV_State_Function(&OV_Flag);
            UV_State_Function(&UV_Flag);
            OT_State_Function(&OT_Flag);
            UT_State_Function(&UT_Flag);
            CHG_State_Function(&CHG_Flag, &g_current);
            DSG_State_Function(&DSG_Flag, &g_current);
            // 周期性打印（保持原样）
            if (++loop_counter >= PRINT_INTERVAL) {
                /* ... 原有的打印代码 ... */ loop_counter = 0;

                uint16_t voltages[5];
                float temp;
                uint8_t err;

                if (VCC_BAT_ALL_MV(voltages, &err) == 0) {
                    uint8_t soc_pct[5];
                    for (uint8_t c = 0; c < 5; c++) {
                        (void)BMS_SOC_Update(&s_cell_soc[c], voltages[c], g_current, (uint32_t)(PRINT_INTERVAL * 100U));
                        soc_pct[c] = BMS_SOC_GetPercent(&s_cell_soc[c]);
                    }
                    Serial_Printf("V:%d,%d,%d,%d,%d\r\n",
                                  voltages[0], voltages[1], voltages[2], voltages[3], voltages[4]);
                    Serial_Printf("SOC:%u%%,%u%%,%u%%,%u%%,%u%%\r\n",
                                  soc_pct[0], soc_pct[1], soc_pct[2], soc_pct[3], soc_pct[4]);
                } else {
                    Serial_Printf("V FAIL\r\n");
                }

                if (TemperaTure_TS1(&temp, &err) == 0) {
                    Serial_Printf("T:%.1f\r\n", temp);
                } else {

                    Serial_Printf("T FAIL\r\n");
                }

                Serial_Printf("I:%.3f\r\n", g_current);

                // MOS 状态打印
                uint8_t sys_ctrl2;
                if (BQ76920_ReadReg(BQ76920_SYS_CTRL2, &sys_ctrl2) == 0) {
                    uint8_t chg = (sys_ctrl2 >> 0) & 1;
                    uint8_t dsg = (sys_ctrl2 >> 1) & 1;
                    Serial_Printf("MOS: CHG=%s DSG=%s\r\n",
                                  chg ? "ON" : "OFF", dsg ? "ON" : "OFF");
                }

                // 标志位打印
                Serial_Printf("Flags: OV=%d UV=%d OT=%d UT=%d CHG=%d DSG=%d\r\n",
                              OV_Flag, UV_Flag, OT_Flag, UT_Flag, CHG_Flag, DSG_Flag);
            }
            // 恢复检测
            OV_State_Check_Function(&OV_Flag);
            UV_State_Check_Function(&UV_Flag);
            OT_State_Check_Function(&OT_Flag);
            UT_State_Check_Function(&UT_Flag);
            CHG_State_Clear_Function(&CHG_Flag, &g_current);
            DSG_State_Clear_Function(&DSG_Flag, &g_current);
            // MOS 组合控制
            Flag_State_Function(&OV_Flag, &UV_Flag, &OT_Flag, &UT_Flag, &CHG_Flag, &DSG_Flag);
            // 被动均衡控制
            VD_Open_Function(&CHG_Flag);
            // 串口命令处理
            if (cmd_ready) {
                cmd_ready = false;                  // 处理完立即清除
                debug_uart_process_cmd(cmd_buf);
            }
            //  处理板间通信查询
            COMM_Process();
            delay_ms(100);
        }
}
