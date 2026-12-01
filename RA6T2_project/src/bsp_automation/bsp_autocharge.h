#ifndef __BSP_AUTOCHARGE_H__
#define __BSP_AUTOCHARGE_H__

#include "hal_data.h"
#include <stdbool.h>
#include "bsp_automation.h"  
#include "battery_monitor/bsp_battery_monitor.h"
#include "bms_uart/bsp_bms_uart.h"
#include "motor_axis/bsp_motor_axis.h"
#include "servo/bsp_servo.h"
#include <stdio.h>

extern bool g_charge_run;

void AutoCharge_Init(void);
void AutoCharge_Process(void);
void AutoCharge_Start(void);
void AutoCharge_Stop(void);
uint8_t AutoCharge_FindLowCell(void);

#endif