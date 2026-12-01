#ifndef __BSP_DEBUG_UART_H__
#define __BSP_DEBUG_UART_H__

#include "hal_data.h"
#include "Circular_Queue.h"
#include "string.h"
#include <stdio.h>
#include "motor_axis/bsp_motor_axis.h"
#include "servo/bsp_servo.h"
#include "bms_uart/bsp_bms_uart.h"
#include "bsp_automation/bsp_automation.h"
extern Circular_queue_t uart9_rx;
extern volatile bool uart9_cmd_ready;
extern char cmd_buf[];   



void Debug_UART9_Init(void);
void uart9_send_frame(uint8_t cmd, uint8_t *data, uint8_t len);
#endif
