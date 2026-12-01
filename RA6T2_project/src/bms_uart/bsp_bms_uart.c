#include "bsp_bms_uart.h"
#include "rtos/app_rtos.h"

extern volatile uint32_t g_sys_tick;   /* 1ms 系统滴答 */

Circular_queue_t uart3_rx;
volatile bool g_uart3_tx_complete = false;

/* ========== 电池位置表 ========== */
const battery_pos_t g_battery_pos[5] = {
    { 132.5f,  10.0f, 105.0f },
    { 116.25f,  10.0f, 105.0f },
    { 85.5f,  10.0f, 105.0f },
    { 53.5f,  10.0f, 105.0f },
    { 68.75f,  10.0f, 105.0f }
};

/* ========== BMS 数据缓存 ========== */
bms_data_t g_bms_data = { .valid = false, .fresh = false };

/* ========== 名称表 ========== */
#define CHARGE_STATUS_COUNT 3
static const char *const charge_status_names[CHARGE_STATUS_COUNT] = {
    "Idle", "Charging", "Discharging"
};

/* 故障码与 RA2E1 comm.c 严格对齐：0=正常, 1=过压, 2=欠压, 3=过温, 4=欠温, 5=放电过流(OCD), 6=短路(SCD), 7=其他故障 */
#define FAULT_CODE_COUNT 8
static const char *const fault_names[FAULT_CODE_COUNT] = {
    "Normal",
    "OverVoltage",
    "UnderVoltage",
    "OverTemp",
    "UnderTemp",
    "OverCurrent",
    "ShortCircuit",
    "OtherFault"
};

/* ========== 多项式 CRC-8 (poly = 0x07, init = 0x00，与 RA2E1 comm.c / BQ76920 一致) ========== */
static uint8_t bms_crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        crc = ((crc & 0x80U) != 0U)
              ? (uint8_t)((((unsigned int)crc << 1U) ^ 0x07U) & 0xFFU)
              : (uint8_t)(((unsigned int)crc << 1U) & 0xFFU);
    }
    return crc;
}

/* ========== 初始化 ========== */
void BMS_UART3_Init(void)
{
    fsp_err_t err = R_SCI_B_UART_Open(&bms_uart0_ctrl, &bms_uart0_cfg);
    assert(FSP_SUCCESS == err);
}

/* ========== 回调 ========== */
void bms_uart0_callback(uart_callback_args_t *p_args)
{
    switch (p_args->event)
    {
        case UART_EVENT_RX_CHAR:
            Queue_Wirte(&uart3_rx, (uint8_t*)&p_args->data, 1);
            RTOS_NotifyBmsRxFromISR();
            break;
        case UART_EVENT_TX_COMPLETE:
            g_uart3_tx_complete = true;
            break;
        default:
            break;
    }
}

/* ========== 发送帧 ========== */
void uart3_send_frame(uint8_t cmd, uint8_t *data, uint8_t len)
{
    static uint8_t s_tx_buf[260];   /* 静态发送缓冲（持 BMS 锁独占），防止超时返回导致栈上缓冲悬空 */
    if ((len > 250U) || ((len > 0U) && (data == NULL)))
    {
        return;
    }
    if (!RTOS_BmsLock()) return;

    uint16_t idx = 0U;
    s_tx_buf[idx++] = 0xA5U;
    s_tx_buf[idx++] = 0x5AU;
    s_tx_buf[idx++] = cmd;
    s_tx_buf[idx++] = len;
    for (uint8_t i = 0U; i < len; i++) s_tx_buf[idx++] = data[i];
    uint8_t crc = 0U;
    for (uint16_t i = 0U; i < idx; i++) crc = bms_crc8_update(crc, s_tx_buf[i]);
    s_tx_buf[idx++] = crc;

    /* 必须在启动发送前清零完成标志，防止上次超时遗留中断导致提前返回 */
    g_uart3_tx_complete = false;
    if (R_SCI_B_UART_Write(&bms_uart0_ctrl, s_tx_buf, idx) == FSP_SUCCESS)
    {
        uint32_t t = g_sys_tick;
        while (!g_uart3_tx_complete)
        {
            if ((uint32_t)(g_sys_tick - t) >= 100U) break;   /* 100ms 超时，防 TX_COMPLETE 丢失死等 */
            if (RTOS_IsRunning()) { vTaskDelay(1); }
        }
    }
    RTOS_BmsUnlock();
}

/* ========== 请求数据 ========== */
void uart3_request_data(void)
{
    uart3_send_frame(0x01, NULL, 0);
}

/* ========== 自动换电安全控制：强制关闭充电 MOS ========== */
void uart3_force_chg_off(void)
{
    uart3_send_frame(CMD_FORCE_CHG_OFF, NULL, 0);
}

/* ========== 自动换电安全控制：恢复充电 MOS 自动模式 ========== */
void uart3_restore_chg_auto(void)
{
    uart3_send_frame(CMD_RESTORE_CHG_AUTO, NULL, 0);
}

/* ========== 跨任务安全快照读取（持递归互斥锁整块拷贝，防结构体撕裂） ========== */
bool BMS_GetDataSnapshot(bms_data_t *out)
{
    if (out == NULL) return false;
    if (!RTOS_BmsLock()) return false;
    *out = g_bms_data;
    RTOS_BmsUnlock();
    return out->valid;
}

void BMS_ClearFresh(void)
{
    if (!RTOS_BmsLock()) return;
    g_bms_data.fresh = false;
    RTOS_BmsUnlock();
}

bool BMS_ConsumeFreshSnapshot(bms_data_t *out)
{
    if (out == NULL) return false;
    if (!RTOS_BmsLock()) return false;
    bool ok = g_bms_data.fresh && g_bms_data.valid;
    if (ok)
    {
        *out = g_bms_data;
        g_bms_data.fresh = false;
    }
    RTOS_BmsUnlock();
    return ok;
}

/* ========== 接收状态机（带 50ms 字节间超时复位与长度上限防护） ========== */
static uint8_t  u3_state, u3_cmd, u3_len, u3_idx, u3_buf[64], u3_crc;
static uint32_t u3_last_rx_tick = 0U;

void uart3_process_rx(void)
{
    uint8_t byte;
    if ((u3_state != 0U) && ((uint32_t)(g_sys_tick - u3_last_rx_tick) >= 50U))
    {
        u3_state = 0U; /* 帧间超时自动重同步 */
    }
    while (Queue_Read(&uart3_rx, &byte, 1))
    {
        u3_last_rx_tick = g_sys_tick;
        switch (u3_state)
        {
            case 0:
                if (byte == 0xA5U) { u3_state = 1U; u3_crc = bms_crc8_update(0U, byte); }
                break;
            case 1:
                if (byte == 0x5AU) { u3_state = 2U; u3_crc = bms_crc8_update(u3_crc, byte); }
                else if (byte == 0xA5U) { u3_state = 1U; u3_crc = bms_crc8_update(0U, byte); }
                else u3_state = 0U;
                break;
            case 2:
                u3_cmd = byte; u3_crc = bms_crc8_update(u3_crc, byte); u3_state = 3U;
                break;
            case 3:
                if (byte > sizeof(u3_buf)) { u3_state = 0U; break; }
                u3_len = byte; u3_crc = bms_crc8_update(u3_crc, byte); u3_idx = 0U;
                u3_state = (u3_len == 0U) ? 5U : 4U;
                break;
            case 4:
                u3_buf[u3_idx++] = byte; u3_crc = bms_crc8_update(u3_crc, byte);
                if (u3_idx >= u3_len) u3_state = 5U;
                break;
            case 5:
                if (byte == u3_crc) uart3_frame_handler(u3_cmd, u3_buf, u3_len);
                u3_state = 0U;
                break;
            default:
                u3_state = 0U;
                break;
        }
    }
}

/* ========== 帧处理 ========== */
void uart3_frame_handler(uint8_t cmd, uint8_t *data, uint8_t len)
{
    switch (cmd)
    {
        case 0x81:
        {
            if (len < 11U)   /* 兼容旧 11 字节与新版 12+ 字节（含 mos_status） */
            {
                printf("BMS reply invalid len=%u\r\n", (unsigned)len);
                break;
            }

            /* 电压：5 字节，20mV/LSB */
            for (int i = 0; i < 5; i++)
            {
                g_bms_data.voltages[i] = (uint16_t)data[i] * 20;
            }

            /* 温度：data[5]~data[8]，4 字节小端序，单位 0.1°C */
            g_bms_data.temperature = (int32_t)(
                (uint32_t)data[5]       |
                ((uint32_t)data[6] << 8)  |
                ((uint32_t)data[7] << 16) |
                ((uint32_t)data[8] << 24)
            );

            g_bms_data.charge_status = data[9];
            g_bms_data.fault         = data[10];
            uint8_t mos_status       = (len >= 12U) ? data[11] : 0U;    // bit0=CHG, bit1=DSG

            g_bms_data.valid         = true;
            g_bms_data.fresh         = true;

          printf("BMS => V1:%u V2:%u V3:%u V4:%u V5:%u | Temp:%.1fC | ",
                  g_bms_data.voltages[0], g_bms_data.voltages[1],
                  g_bms_data.voltages[2], g_bms_data.voltages[3],
                  g_bms_data.voltages[4],
                  (double)g_bms_data.temperature / 10.0);

          if (data[9] < CHARGE_STATUS_COUNT)
              printf("%s", charge_status_names[data[9]]);
          else
              printf("Chg?%u", data[9]);

          printf(" | ");
          if (data[10] < FAULT_CODE_COUNT)
              printf("%s", fault_names[data[10]]);
          else
              printf("Fault:0x%02X", data[10]);

          /* 打印 MOS 硬件状态 */
          printf(" | MOS: CHG=%s DSG=%s",
                 (mos_status & 0x01) ? "ON" : "OFF",
                 (mos_status & 0x02) ? "ON" : "OFF");

          printf("\r\n");
          break;
				}
			}
}
