#ifndef __BSP_KEY_H__
#define __BSP_KEY_H__

#include "hal_data.h"

#define KEY1_SW2_PIN  BSP_IO_PORT_11_PIN_14
#define KEY2_SW3_PIN  BSP_IO_PORT_12_PIN_02
/*实现无阻塞状态机按键*/
uint32_t Key_Scan(bsp_io_port_pin_t key);

#endif