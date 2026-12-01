#ifndef __BSP_SCREEN_UART_H__
#define __BSP_SCREEN_UART_H__

#include "hal_data.h"
#include "debug_uart/Circular_Queue.h"
#include <stdbool.h>

/* ========== 串口屏帧协议 ========== */
#define SCREEN_FRAME_HEAD1  0x5A
#define SCREEN_FRAME_HEAD2  0xA5
#define SCREEN_CMD_WRITE_VP 0x82    /* 写变量地址 */
#define SCREEN_CMD_READ_VP  0x83    /* 读变量地址 (触控事件上报) */
#define SCREEN_CMD_PAGE     0x80    /* 页面切换 */

/* ========== 页面ID ========== */
#define SCREEN_PAGE_STANDBY   0
#define SCREEN_PAGE_PROGRESS  1
#define SCREEN_PAGE_COMPLETE  2

/* ========== 触控按键值 (与 TouchWidget.csv 一致) ========== */
#define SCREEN_KEY_START_SWAP     0x10
#define SCREEN_KEY_EMERGENCY_STOP 0x20
#define SCREEN_KEY_DONE           0x30

/* ========== 触控事件结构体 ========== */
typedef struct {
    uint8_t page_id;
    uint8_t key_code;
    uint8_t event_type;     /* 0=按下, 1=释放 */
    bool    fresh;
} screen_touch_event_t;

/* ========== 全局变量 ========== */
extern Circular_queue_t screen_uart_rx;
extern volatile bool g_screen_uart_tx_done;
extern screen_touch_event_t g_screen_touch;

/* ========== API ========== */

/**
 * @brief 初始化屏幕通信 UART (SCI3, 115200-8-N-1)
 * @note  FSP 已配置 screen_uart3_callback / SCI3
 */
void Screen_UART_Init(void);

/**
 * @brief 屏幕 UART 接收处理 (主循环中调用)
 */
void screen_uart_process_rx(void);

/**
 * @brief 发送写 VP 文本命令 (GB2312 编码)
 * @param vp_addr  变量地址 (16-bit)
 * @param text     文本字符串
 */
void screen_write_vp_text(uint16_t vp_addr, const char *text);

/**
 * @brief 发送写 VP 数值命令 (16-bit 整数)
 * @param vp_addr  变量地址
 * @param value    16-bit 数值
 */
void screen_write_vp_value(uint16_t vp_addr, uint16_t value);

/**
 * @brief 发送切换页面命令
 * @param page_id  目标页面 ID (0/1/2)
 */
void screen_switch_page(uint8_t page_id);

/**
 * @brief 发送切换图标命令 (写入图片ID到图标控件)
 * @param vp_addr  图标控件的 VP 地址
 * @param image_id 图片ID (0~65535)
 */
void screen_set_icon(uint16_t vp_addr, uint16_t image_id);

/**
 * @brief 写文本到encoding=6控件 (每字符占16bit字, ASCII高位补0x00)
 */
void screen_write_vp_text_w(uint16_t vp, const char *text);

/**
 * @brief 轮询触摸状态 (读取系统寄存器 0x0901)
 * @note  每500ms调用一次, 有触摸事件时自动填充 g_screen_touch
 */
void screen_poll_touch(void);

#endif /* __BSP_SCREEN_UART_H__ */
