#ifndef __BSP_BMS_UART_H__
#define __BSP_BMS_UART_H__
#include "hal_data.h"
#include "stdio.h"
#include "debug_uart/Circular_Queue.h"

/* ---------- 电池位置 ---------- */
typedef struct {
    float x_mm;
    float y_mm;
    float z_mm;
} battery_pos_t;

/* ---------- BMS 数据缓存 ---------- */
typedef struct {
    uint16_t  voltages[5];
    int32_t  temperature;
    uint8_t charge_status;
    uint8_t fault;
    bool    valid;
    bool    fresh;
} bms_data_t;

/* 位置表 */
extern const battery_pos_t g_battery_pos[5];

/* 最新 BMS 数据 */
extern bms_data_t g_bms_data;

extern Circular_queue_t uart3_rx;

void BMS_UART3_Init(void);
void uart3_send_frame(uint8_t cmd, uint8_t *data, uint8_t len);
void uart3_process_rx(void);
void uart3_frame_handler(uint8_t cmd, uint8_t *data, uint8_t len);
void uart3_request_data(void);

/* ========== 自动换电安全控制命令 ========== */
#define CMD_FORCE_CHG_OFF   0x05   // 强制关闭充电 MOS（换电开始）
#define CMD_RESTORE_CHG_AUTO 0x06  // 恢复充电 MOS 自动控制（换电完成）

void uart3_force_chg_off(void);
void uart3_restore_chg_auto(void);
bool BMS_GetDataSnapshot(bms_data_t *out);
void BMS_ClearFresh(void);
bool BMS_ConsumeFreshSnapshot(bms_data_t *out);

#endif