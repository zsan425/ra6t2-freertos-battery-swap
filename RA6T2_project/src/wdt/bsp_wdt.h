#ifndef __BSP_WDT_H__
#define __BSP_WDT_H__

#include "hal_data.h"

void WDT_Init(void);
void WDT_Feed(void);

/* 供 hal_entry 读取保存的步数 */
extern uint32_t g_saved_x_steps;
extern uint32_t g_saved_y_steps;
extern uint32_t g_saved_z_steps;
extern uint32_t g_wdt_magic;

#define WDT_MAGIC  0xA5A5A5A5

#endif