#include "bsp_key.h"

#define KEY_NUM 2


/* 引脚映射表（索引对应引脚） */
static const bsp_io_port_pin_t key_pins[KEY_NUM] = {
    KEY1_SW2_PIN,   // 索引0
    KEY2_SW3_PIN    // 索引1
};

/* 每个按键的上次电平 */
static bsp_io_level_t last_level[KEY_NUM] = {
    BSP_IO_LEVEL_HIGH,
    BSP_IO_LEVEL_HIGH
};

/* 根据引脚宏查找索引 */
static uint8_t key_index(bsp_io_port_pin_t key)
{
    uint8_t i;
    for (i = 0; i < KEY_NUM; i++)
    {
        if (key_pins[i] == key)
            return i;
    }
    return 0xFF;  // 未找到
}

uint32_t Key_Scan(bsp_io_port_pin_t key)
{
    uint8_t idx;
    bsp_io_level_t cur;
    uint32_t pressed = 0;

    idx = key_index(key);
    if (idx >= KEY_NUM)
        return 0;

    R_IOPORT_PinRead(&g_ioport_ctrl, key, &cur);

    if (last_level[idx] == BSP_IO_LEVEL_HIGH && cur == BSP_IO_LEVEL_LOW)
        pressed = 1;

    last_level[idx] = cur;

    return pressed;
}