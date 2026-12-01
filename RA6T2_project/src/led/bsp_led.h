#ifndef __BSP_LED_H__
#define __BSP_LED_H__
#include "hal_data.h"

#define LED1_ON R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_13_PIN_01,BSP_IO_LEVEL_LOW)
#define LED2_ON R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_13_PIN_03, BSP_IO_LEVEL_LOW)

#define LED1_OFF R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_13_PIN_01,BSP_IO_LEVEL_HIGH)
#define LED2_OFF R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_13_PIN_03, BSP_IO_LEVEL_HIGH)

#define LED1_TOGGLE R_PORT13->PODR ^= 1<<(BSP_IO_PORT_13_PIN_01 & 0xFF)
#define LED2_TOGGLE R_PORT13->PODR ^= 1<<(BSP_IO_PORT_13_PIN_03 & 0xFF)
void LED_Init(void);

#endif
