#include "comm.h"
#include "hal_data.h"             // 提供 g_uart_comm_ctrl、g_uart_comm_cfg
#include "r_sci_uart.h"           // UART API 声明
#include "Circular_Queue.h"
#include "BQ76920.h"
#include "debug_uart.h"           // 调试串口打印
#include <string.h>

/* ========== 外部电池状态标志（在 hal_entry.c 中定义） ========== */
extern uint8_t OV_Flag;
extern uint8_t UV_Flag;
extern uint8_t OT_Flag;
extern uint8_t UT_Flag;
extern uint8_t OCD_Flag;
extern uint8_t SCD_Flag;
extern uint8_t CHG_Flag;
extern uint8_t DSG_Flag;
extern uint8_t g_force_chg_off;

/* ========== 私有的接收环形队列 ========== */
static Circular_queue_t comm_rx_queue;

/* ========== 发送完成标志 ========== */
static volatile bool comm_tx_done = false;

/* ========== 板间通信 UART 回调 ========== */
void comm_callback(uart_callback_args_t *p_args)
{
    switch (p_args->event)
    {
        case UART_EVENT_RX_CHAR:
            Queue_Wirte(&comm_rx_queue, (uint8_t *)&p_args->data, 1);
            break;
        case UART_EVENT_TX_COMPLETE:
            comm_tx_done = true;
            break;
        default:
            break;
    }
}

/* ========== 多项式 CRC-8 (poly = 0x07, init = 0x00，与 RA6T2 bsp_bms_uart.c / BQ76920 一致) ========== */
static uint8_t comm_crc8_update(uint8_t crc, uint8_t byte)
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

/* ========== 发送一帧数据 (A5 5A + CMD + LEN + DATA + CRC8) ========== */
void comm_send_frame(uint8_t cmd, uint8_t *data, uint8_t len)
{
    uint8_t buf[256];
    uint8_t idx = 0;
    buf[idx++] = 0xA5;
    buf[idx++] = 0x5A;
    buf[idx++] = cmd;
    buf[idx++] = len;
    for (uint8_t i = 0; i < len; i++)
        buf[idx++] = data[i];

    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < idx; i++)
        crc = comm_crc8_update(crc, buf[i]);
    buf[idx++] = crc;

    comm_tx_done = false;
    if (R_SCI_UART_Write(&g_uart_comm_ctrl, buf, idx) != FSP_SUCCESS)
    {
        return;
    }
    uint32_t guard = 200000UL;
    while (!comm_tx_done && (guard-- > 0UL)) { }  // 有界等待防丢中断卡死主循环
}

/* ========== 解析状态机 ========== */
static uint8_t rx_state = 0;
static uint8_t rx_cmd, rx_len, rx_idx;
static uint8_t rx_buf[256];
static uint8_t rx_crc;

static void comm_handle_cmd(uint8_t cmd, uint8_t *data, uint8_t len);


/* ========== 初始化通信 ========== */
void COMM_Init(void)
{
    memset(&comm_rx_queue, 0, sizeof(comm_rx_queue));

    fsp_err_t err = R_SCI_UART_Open(&g_uart_comm_ctrl, &g_uart_comm_cfg);
    if (FSP_SUCCESS != err)
    {
        Serial_Printf("COMM: UART open failed!\r\n");
        while (1);
    }
}

/* ========== 主循环调用：从队列取字节并解析帧 ========== */
void COMM_Process(void)
{
    uint8_t byte;
    while (Queue_Read(&comm_rx_queue, &byte, 1))
    {
        switch (rx_state)
        {
            case 0: // 等待帧头 0xA5
                if (byte == 0xA5U) { rx_state = 1U; rx_crc = comm_crc8_update(0U, byte); }
                break;
            case 1: // 等待帧头 0x5A（收到连续 0xA5 时保留在 state 1，防止丢帧）
                if (byte == 0x5AU) { rx_state = 2U; rx_crc = comm_crc8_update(rx_crc, byte); }
                else if (byte == 0xA5U) { rx_state = 1U; rx_crc = comm_crc8_update(0U, byte); }
                else rx_state = 0U;
                break;
            case 2: // 命令
                rx_cmd = byte; rx_crc = comm_crc8_update(rx_crc, byte); rx_state = 3U;
                break;
            case 3: // 长度
                rx_len = byte; rx_crc = comm_crc8_update(rx_crc, byte); rx_idx = 0U;
                rx_state = (rx_len == 0U) ? 5U : 4U;
                break;
            case 4: // 数据域
                rx_buf[rx_idx++] = byte; rx_crc = comm_crc8_update(rx_crc, byte);
                if (rx_idx >= rx_len) rx_state = 5U;
                break;
            case 5: // CRC8 校验
                if (byte == rx_crc) comm_handle_cmd(rx_cmd, rx_buf, rx_len);
                rx_state = 0U;
                break;
            default:
                rx_state = 0U;
                break;
        }
    }
}

/* ========== 命令分发：0x01 查询 / 0x05 换电强关充电 MOS / 0x06 恢复充电 MOS ========== */
static void comm_handle_cmd(uint8_t cmd, uint8_t *data, uint8_t len)
{
    uint8_t reg_err = 0;
    (void)data;
    (void)len;

    if (cmd == 0x01)
    {
        comm_send_response();
        Serial_Printf("[Test] OK\r\n");
    }
    else if (cmd == 0x05)
    {
        /* 锁存换电禁充标志并立即关断 CHG FET，防止主循环 Flag_State_Function 100ms 内重新打开 */
        g_force_chg_off = 1U;
        (void)BQ76920_ControlFET(CHG_OFF, &reg_err);
        Serial_Printf("[COMM] Force CHG OFF (latched)\r\n");
    }
    else if (cmd == 0x06)
    {
        /* 仅释放换电禁充锁存，绝不绕过 OV/OT/UT/OCD/SCD 保护直接硬开 CHG_ON */
        g_force_chg_off = 0U;
        Serial_Printf("[COMM] Release CHG inhibit (auto policy)\r\n");
    }
}

void comm_send_response(void)
{
    uint8_t  tx_data[12];         // 5 电压 + 4 温度 + 2 标志 + 1 MOS 状态（与 RA6T2 严格对齐）
    uint16_t voltages_mV[5];
    uint8_t  err = 0;
    float    temp_c = 0.0f;

    /* 1) 5 节电压（每节 1 字节，20 mV/LSB） */
    if (VCC_BAT_ALL_MV(voltages_mV, &err) == 0)
    {
        for (int i = 0; i < 5; i++)
        {
            uint16_t v = voltages_mV[i] / 20;
            if (v > 255) v = 255;
            tx_data[i] = (uint8_t)v;
        }
    }
    else
    {
        memset(tx_data, 0, 5);
    }

    /* 2) 温度（有符号 32 位，单位 0.1 °C，小端序） */
    int32_t temp_int = 0;
    if (TemperaTure_TS1(&temp_c, &err) == 0)
    {
        temp_int = (int32_t)(temp_c * 10.0f);   // 0.1 °C per LSB
    }
    tx_data[5] = (uint8_t)(temp_int & 0xFF);
    tx_data[6] = (uint8_t)((temp_int >> 8) & 0xFF);
    tx_data[7] = (uint8_t)((temp_int >> 16) & 0xFF);
    tx_data[8] = (uint8_t)((temp_int >> 24) & 0xFF);

    /* 3) 充电状态（0 空闲，1 充电，2 放电） */
    uint8_t chg = 0;
    if (CHG_Flag && !DSG_Flag)      chg = 1;
    else if (DSG_Flag)              chg = 2;
    tx_data[9] = chg;

    /* 4) 故障状态（0 正常，1 过压，2 欠压，3 过温，4 欠温，5 放电过流 OCD，6 短路 SCD） */
    uint8_t fault = 0;
    if (SCD_Flag)       fault = 6;
    else if (OCD_Flag)  fault = 5;
    else if (OT_Flag)   fault = 3;
    else if (UT_Flag)   fault = 4;
    else if (OV_Flag)   fault = 1;
    else if (UV_Flag)   fault = 2;
    tx_data[10] = fault;

    /* 5) MOS 硬件状态（bit0=CHG, bit1=DSG） */
    uint8_t sys_ctrl2 = 0;
    (void)BQ76920_ReadReg(BQ76920_SYS_CTRL2, &sys_ctrl2);
    tx_data[11] = (uint8_t)(sys_ctrl2 & 0x03U);

    /* 6) 发送响应帧（命令 0x81，数据长度 12） */
    comm_send_frame(0x81, tx_data, 12);
}
