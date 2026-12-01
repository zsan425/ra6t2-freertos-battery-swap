#ifndef __BSP_BATTERY_MONITOR_H__
#define __BSP_BATTERY_MONITOR_H__

#include "hal_data.h"

/* ========== 用户可配置宏 ========== */
#define BATMON_SCAN_INTERVAL_MS     300000U  /* 5 分钟自动扫描一次 */
#define BATMON_LOW_VOLTAGE_MV       3900U     /* 低电量阈值（mV），18650 约 3.5V */
#define BATMON_EMPTY_MV            1500U	/*  空位阈值*/
void BATMON_Init(void);
void BATMON_Process(void);
void BATMON_Trigger(void);      /* 手动/周期触发（请求 BMS 后分析） */
void BATMON_Check(void);        /* 直接使用缓存数据打印 */

#endif
