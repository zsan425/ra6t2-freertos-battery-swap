#ifndef __BSP_AUTOMATION_H__
#define __BSP_AUTOMATION_H__

#include "hal_data.h"
#include <stdbool.h>
#include "motor_axis/bsp_motor_axis.h"
#include "servo/bsp_servo.h"
#include "bms_uart/bsp_bms_uart.h"
#include "bsp_autocharge.h"   
typedef enum {
    ASTATE_IDLE = 0,
    ASTATE_SEND_BMS_REQ,
    ASTATE_WAIT_BMS_RESP,
    ASTATE_ANALYZE_BMS,           /* 一次性完成空位+最佳电池查找 */
    ASTATE_MOVE_XY_TO_PICKUP,
    ASTATE_MOVE_Z_DOWN_PICKUP,
    ASTATE_GRIP_PRE_DELAY,
    ASTATE_GRIP_POST_DELAY,
    ASTATE_MOVE_Z_UP_PICKUP,
    ASTATE_MOVE_XY_TO_EMPTY_PARK,       /* 旧（空）电池 → 专用停放位 */
    ASTATE_MOVE_Z_DOWN_EMPTY_PARK,
    ASTATE_RELEASE_PRE_DELAY,
    ASTATE_RELEASE_POST_DELAY,
    ASTATE_MOVE_Z_UP_AFTER_PARK,         /* 空电池放到停放位后，升 Z 8万脉冲再动 XY */

    /* 以下直接使用预存的 best_cell，无需再次查找 */
    ASTATE_MOVE_XY_TO_BEST,
    ASTATE_MOVE_Z_DOWN_BEST,
    ASTATE_GRIP3_PRE_DELAY,
    ASTATE_GRIP3_POST_DELAY,
		ASTATE_MOVE_Z_UP_AFTER_GRIP3,
    ASTATE_MOVE_XY_TO_DELIVER,
    ASTATE_MOVE_Z_DOWN_DELIVER,
    ASTATE_RELEASE3_PRE_DELAY,
    ASTATE_RELEASE3_POST_DELAY,

    /* ============ 空电池回仓：专用停放位 → best_cell 仓位（best_cell 腾出的位置） ============ */
    ASTATE_RETURN_EMPTY_BATTERY,
    ASTATE_RETURN_MOVE_XY_TO_PARK,       /* XY → 专用停放位 */
    ASTATE_RETURN_MOVE_Z_DOWN_PARK,      /* Z 下降 */
    ASTATE_RETURN_GRIP_PRE_DELAY,        /* 舵机夹起空电池 */
    ASTATE_RETURN_GRIP_POST_DELAY,
    ASTATE_RETURN_MOVE_Z_UP_PARK,        /* Z 上升（取走空电池） */
    ASTATE_RETURN_MOVE_XY_TO_SLOT,       /* XY → best_cell 仓位 */
    ASTATE_RETURN_MOVE_Z_DOWN_SLOT,      /* Z 下降 */
    ASTATE_RETURN_RELEASE_PRE_DELAY,     /* 舵机松开，放下空电池 */
    ASTATE_RETURN_RELEASE_POST_DELAY,
    ASTATE_RETURN_MOVE_Z_UP_80000,       /* Z 上升 8 万脉冲 */
    ASTATE_RETURN_GRIP2_PRE_DELAY,       /* 舵机夹紧（准备下压） */
    ASTATE_RETURN_GRIP2_POST_DELAY,
    ASTATE_RETURN_MOVE_Z_DOWN_55000,     /* Z 下降 5.5 万脉冲（下压入仓） */
    ASTATE_RETURN_MOVE_Z_UP_FINAL,       /* Z 上升 */
    ASTATE_RETURN_RELEASE2_PRE_DELAY,    /* 舵机松开 */
    ASTATE_RETURN_RELEASE2_POST_DELAY,
    ASTATE_RETURN_FINISH,                /* 归位：Z 回零 → XY 回零 */

    ASTATE_MOVE_Z_UP_AFTER_DELIVER,      /* 装车后升 Z 8万脉冲，等 Z 到位再进回仓步骤 */
    ASTATE_MOVE_XY_HOME_FINAL,

    ASTATE_DONE,
    ASTATE_ERROR
} auto_state_t;

extern volatile bool g_auto_run;
extern volatile bool g_auto_estop;

void Auto_Init(void);
void Auto_Process(void);
void Auto_Start(void);
void Auto_Stop(void);

uint16_t Auto_FindBestCell(void);
uint8_t  Auto_FindEmptySlot(void);

/** @brief 获取当前自动化状态 (供HMI同步用) */
auto_state_t Auto_GetState(void);

#endif
