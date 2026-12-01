#ifndef __BSP_HMI_MANAGER_H__
#define __BSP_HMI_MANAGER_H__

#include "hal_data.h"
#include "screen_uart/bsp_screen_uart.h"
#include "bsp_automation/bsp_automation.h"
#include <stdbool.h>

/* ========================================================================
 *  VP 地址 — 与 UI Editor DisplayWidget.csv 2024-08-01 最终版对齐
 * ======================================================================== */

/* ---------- 页面0: 待机主页 ---------- */
#define VP_P0_TIME          0x1000  /* time_label   "12:36:45"   8B */
#define VP_P0_DATE          0x1010  /* date_label   "2026-08-01" 16B */
#define VP_P0_TEMP_TITLE    0x1020  /* temp_title   静态 "电池仓温度" */
#define VP_P0_STATE_TEXT    0x1040  /* state_text   "正常"        14B */
#define VP_P0_STATE_INFO    0x1050  /* state_info   "状态: 就绪"  16B */
#define VP_P0_EST_TITLE     0x1060  /* est_title    静态 "预计" */
#define VP_P0_EST_VALUE     0x1070  /* est_value    "~3分钟"      16B */
#define VP_P0_BAT_TITLE     0x1080  /* bat_available 静态 "可用电池" */
#define VP_P0_BAT_VALUE     0x1090  /* bat_label    电池数(16bit数) 2B */
#define VP_P0_STATION       0x10A0  /* station_name 静态 */
#define VP_P0_SUBTITLE      0x10B0  /* subtitle     静态 */
#define VP_P0_STATUS_TEXT   0x10D0  /* status_text  备用状态      8B */
#define VP_P0_TEMP_VALUE    0x10E0  /* temp_value   "25.0 C"      16B */
#define VP_P0_STATUS_LED    0x2010  /* status_led   图标          16B */
#define VP_P0_LOGO          0x008F  /* logo_icon    静态 */

/* ---------- 页面0: 5个电池位动态值 ---------- */
/* bat_x_v_VALUE = 电压值字符串, bat_x_vol_VALUE = 电量%字符串 */
#define VP_P0_BAT1_V        0x2320  /* bat_1_v_VALUE   8B */
#define VP_P0_BAT1_VOL      0x2329  /* bat_1_vol_VALUE 8B */
#define VP_P0_BAT2_V        0x2340  /* bat_2_v_VALUE   8B */
#define VP_P0_BAT2_VOL      0x2349  /* bat_2_vol_VALUE 8B (CSV写0x3349疑似笔误) */
#define VP_P0_BAT3_V        0x2360  /* bat_3_v_VALUE   8B */
#define VP_P0_BAT3_VOL      0x2369  /* bat_3_vol_VALUE 8B */
#define VP_P0_BAT4_V        0x2380  /* bat_4_v_VALUE   8B */
#define VP_P0_BAT4_VOL      0x2389  /* bat_4_vol_VALUE 8B */
#define VP_P0_BAT5_V        0x23A0  /* bat_5_v_VALUE   8B */
#define VP_P0_BAT5_VOL      0x23A9  /* bat_5_vol_VALUE 8B */

/* ---------- 页面1+2 共用 ---------- */
#define VP_P12_TIME         0x2202  /* time_label   "12:36:45"   20B */
#define VP_P12_DATE         0x2216  /* date_label  日期          20B */

/* ---------- 页面1: 换电进行中 ---------- */
#define VP_P1_STATE         0x1100  /* state_info   "运行中"     10B */
#define VP_P1_STEP1_LABEL   0x1110  /* step1_label  静态 */
#define VP_P1_STEP2_LABEL   0x1120  /* step2_label  静态 */
#define VP_P1_STEP_DESC     0x1180  /* step_desc    步骤描述     20B */
#define VP_P1_REMAIN_TIME   0x1140  /* remain_time  "剩余 02:45" 20B */
#define VP_P1_STEP3_LABEL   0x1150  /* step3_label  静态 */
#define VP_P1_STEP4_LABEL   0x1160  /* step4_label  静态 */
#define VP_P1_STEP1_ICON    0x2100  /* step1_icon */
#define VP_P1_STEP2_ICON    0x2110  /* step2_icon */
#define VP_P1_STEP3_ICON    0x2120  /* step3_icon */
#define VP_P1_STEP4_ICON    0x2130  /* step4_icon */

/* ---------- 页面2: 换电完成 ---------- */
#define VP_P2_STATUS        0x1200  /* status_p2    "完成"       10B */
#define VP_P2_TITLE         0x1210  /* complete_title 静态 "换电完成" */
#define VP_P2_ELAPSED       0x1230  /* elapsed_time "2:48"       12B */
#define VP_P2_ELAPSED_LABEL 0x1240  /* elapsed_label 静态 */
#define VP_P2_BAT_ID        0x1250  /* battery_id   "BAT-..."    20B */
#define VP_P2_BAT_LABEL     0x1260  /* battery_label 静态 */
#define VP_P2_COST           0x1270  /* cost_value   "0.00"       10B */
#define VP_P2_COST_LABEL    0x1280  /* cost_label   静态 */
#define VP_P2_SUCCESS_ICON  0x2200  /* success_icon (icon_0+icon_1共用) */

/* ========================================================================
 *  图标ID — 屏内每个icon控件的图片列表从1开始编号
 * ======================================================================== */
#define IMG_STEP_DONE       3
#define IMG_STEP_ACTIVE     2
#define IMG_STEP_PENDING    1
#define IMG_STATUS_GREEN    1
#define IMG_STATUS_RED      2
#define IMG_SUCCESS_VISIBLE 1

/* ========================================================================
 *  按键 (TouchWidget.csv)
 * ======================================================================== */
#define KEY_START           0x10
#define KEY_STOP            0x20
#define KEY_DONE            0x30

/* ========================================================================
 *  步骤枚举
 * ======================================================================== */
typedef enum {
    HMI_STEP_IDLE       = 0,
    HMI_STEP_LOCATING   = 1,
    HMI_STEP_REMOVING   = 2,
    HMI_STEP_INSTALLING = 3,
    HMI_STEP_CHECKING   = 4,
} hmi_step_t;

/* ========================================================================
 *  API
 * ======================================================================== */
void HMI_Init(void);
void HMI_HandleTouch(void);
void HMI_UpdateStandby(void);
void HMI_SyncAutoState(auto_state_t state);
void HMI_ShowComplete(uint32_t elapsed_sec, const char *bat_id, float cost);
void HMI_EmergencyStop(void);
void HMI_GoStandby(void);
uint8_t HMI_GetCurrentPage(void);

#endif
