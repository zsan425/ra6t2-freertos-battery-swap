#include "bsp_battery_monitor.h"
#include "bms_uart/bsp_bms_uart.h"
#include "bsp_automation/bsp_automation.h"
#include <stdio.h>

/* ==================== 内部状态 ==================== */
typedef enum {
    BATM_IDLE = 0,
    BATM_WAIT_RESP
} batm_state_t;

static batm_state_t s_state            = BATM_IDLE;
static uint32_t    s_req_tick          = 0;
static uint32_t    s_last_scan_tick    = 0;
static uint32_t    s_req_timeout_ms    = 1000U;

extern volatile uint32_t g_sys_tick;

/* ==================== 初始化 ==================== */
void BATMON_Init(void)
{
    s_state          = BATM_IDLE;
    s_last_scan_tick = g_sys_tick;
}

/* ==================== 主循环调用：周期触发 + 等待回复 ==================== */
void BATMON_Process(void)
{
        /* 周期触发 */
    if ((g_sys_tick - s_last_scan_tick) >= BATMON_SCAN_INTERVAL_MS)
    {
        BATMON_Trigger();              
    }

    /* 等待 BMS 回复 */
    if (s_state == BATM_WAIT_RESP)
    {
        if (g_bms_data.fresh && !g_auto_run)
        {
            g_bms_data.fresh = false;
            s_state          = BATM_IDLE;
            BATMON_Check();
            s_last_scan_tick = g_sys_tick;   /* 重置周期 */
        }
        else if ((g_sys_tick - s_req_tick) >= s_req_timeout_ms)
        {
            s_state = BATM_IDLE;
            printf("[BAT] Scan timeout, no BMS reply\r\n");
        }
    }
}

/* ==================== 手动/周期触发 ==================== */
void BATMON_Trigger(void)
{
    if (g_auto_run) return;           /* 自动化运行中不打扰 */
    if (s_state != BATM_IDLE) return;

    g_bms_data.fresh = false;         /* 丢弃旧标志，只等新数据 */
    uart3_request_data();             /* 发送 0x01 请求 */
    s_req_tick = g_sys_tick;
		s_last_scan_tick = g_sys_tick;
    s_state    = BATM_WAIT_RESP;
}

/* ==================== 打印当前缓存数据（仅非空位参加低电量判定） ==================== */
void BATMON_Check(void)
{
    if (!g_bms_data.valid)
    {
        printf("[BAT] No valid BMS data\r\n");
        return;
    }

    printf("=== Battery Check ===\r\n");

    bool   low_found = false;
    uint8_t low_cells[5];
    uint8_t low_count = 0;

    for (uint8_t i = 0; i < 5; i++)
    {
        uint16_t mv = g_bms_data.voltages[i];

        printf(" Cell%d: %umV", i + 1, mv);

        if (mv < BATMON_EMPTY_MV)                  /* 空位 → 不参与低电量 */
        {
            printf(" Empty\r\n");
        }
        else if (mv < BATMON_LOW_VOLTAGE_MV)       /* 低电量 */
        {
            printf(" LOW\r\n");
            low_cells[low_count++] = i + 1;
            low_found = true;
        }
        else
        {
            printf(" OK\r\n");
        }
    }

    printf(" Temp: %.1fC\r\n", (double)g_bms_data.temperature / 10.0);

    if (low_found)
    {
        printf("Need charge: ");
        for (uint8_t i = 0; i < low_count; i++)
        {
            printf("Cell%d", low_cells[i]);
            if (i < low_count - 1) printf(", ");
        }
        printf("\r\n");
    }
    else
    {
        printf("All cells OK\r\n");
    }
}