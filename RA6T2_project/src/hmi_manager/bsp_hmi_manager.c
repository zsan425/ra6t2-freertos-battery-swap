#include "bsp_hmi_manager.h"
#include "bms_uart/bsp_bms_uart.h"
#include "common/soc_lookup.h"
#include "rtos/app_rtos.h"
#include <stdio.h>
#include <string.h>

extern volatile uint32_t g_sys_tick;
#define SWAP_TOTAL_SEC  165
#define REFRESH_MS      200

static uint8_t    hmi_page       = 0;
static hmi_step_t hmi_step_prev  = HMI_STEP_IDLE;
static uint32_t   hmi_refresh    = 0;
static uint32_t   hmi_swap_start = 0;
static uint32_t   hmi_remain_sec = 0;
static uint32_t   hmi_countdown  = 0;
static bool       hmi_need_full  = true;
/* 页面2数据缓存 */
static uint32_t   p2_elapsed = 0;
static char       p2_bat_id[20];
static float      p2_cost = 0;

static void page_full_refresh(void);

static void fmt_hm(char *b, uint32_t s) {
    uint8_t m=(uint8_t)(s/60), se=(uint8_t)(s%60);
    b[0]=(char)('0'+m/10); b[1]=(char)('0'+m%10); b[2]=':';
    b[3]=(char)('0'+se/10); b[4]=(char)('0'+se%10); b[5]=0;
}
static void icon_step(uint16_t vp, hmi_step_t s, hmi_step_t cur) {
    if (vp==VP_P1_STEP1_ICON) return;
    if (s<cur)      screen_set_icon(vp, IMG_STEP_DONE);
    else if (s==cur) screen_set_icon(vp, IMG_STEP_ACTIVE);
    else            screen_set_icon(vp, IMG_STEP_PENDING);
}
static void page_goto(uint8_t pg) {
    screen_switch_page(pg);
    hmi_page=pg; hmi_need_full=true; hmi_refresh=0;
}

/* 电池电压阈值: 低于视为空仓 */
#define BAT_PRESENT_MV  1500U

/* ===== 写单个电池位 v_VALUE + vol_VALUE ===== */
/* idx: 0~4 对应 bat_1~bat_5 */
static void write_bat_slot(const bms_data_t *bms, uint8_t idx)
{
    static const uint16_t v_vp[5]   = {VP_P0_BAT1_V, VP_P0_BAT2_V, VP_P0_BAT3_V, VP_P0_BAT4_V, VP_P0_BAT5_V};
    static const uint16_t vol_vp[5] = {VP_P0_BAT1_VOL, VP_P0_BAT2_VOL, VP_P0_BAT3_VOL, VP_P0_BAT4_VOL, VP_P0_BAT5_VOL};
    char b[16];

    if (bms->valid && bms->voltages[idx] >= BAT_PRESENT_MV) {
        float v = (float)bms->voltages[idx] / 1000.0f;
        /* 电压: 3.85 */
        sprintf(b, "%.2f", (double)v);
        screen_write_vp_text_w(v_vp[idx], b);
        /* 电量%: 用 VoltToSOC 查表（与云平台一致），避免两端显示不一致 */
        int pct = (int)VoltToSOC(bms->voltages[idx]);
        sprintf(b, "%d%%", pct);
        screen_write_vp_text_w(vol_vp[idx], b);
    } else {
        /* 空仓 */
        screen_write_vp_text_w(v_vp[idx], "--");
        screen_write_vp_text_w(vol_vp[idx], "--");
    }
}

/* ===== 页面0 ===== */
static void p0_full(void)
{
    bms_data_t bms;
    (void)BMS_GetDataSnapshot(&bms);
    char b[32]; uint8_t cnt=0;
    /* 可用电池 = 2/3/4 号位(索引1~3)中电压达标的；1/5号位可监测但不可夹取，不计数 */
    if (bms.valid)
        for (uint8_t i=1;i<4;i++)
            if (bms.voltages[i]>=BAT_PRESENT_MV) cnt++;
    screen_write_vp_value(VP_P0_BAT_VALUE, cnt);

    if (bms.valid) { float t=(float)bms.temperature/10.0f; sprintf(b,"%.1f C",(double)t); }
    else sprintf(b,"-- C");
    screen_write_vp_text_w(VP_P0_TEMP_VALUE, b);

    if (bms.valid && bms.fault==0) {
        screen_set_icon(VP_P0_STATUS_LED, IMG_STATUS_GREEN);
    } else if (bms.valid && bms.fault!=0) {
        screen_set_icon(VP_P0_STATUS_LED, IMG_STATUS_RED);
    } else {
        screen_set_icon(VP_P0_STATUS_LED, IMG_STATUS_GREEN);
    }
    screen_write_vp_text_w(VP_P0_EST_VALUE, "~3min");

    /* 5个电池位: 电压 + 电量% */
    for (uint8_t i=0; i<5; i++) write_bat_slot(&bms, i);
}

/* ===== 页面1 ===== */
static void p1_full(void)
{
    char b[24]; char t[8];
    screen_write_vp_text(VP_P1_STATE, "\x8F\xD0\x88\x4C\x4E\x2D");
    screen_write_vp_text(VP_P1_STEP_DESC, "\x6B\x63\x57\x28\x78\x6E\x8B\xA4\x8F\x66\x8F\x86\x4F\x4D\x7F\x6E\x20\x26");
    fmt_hm(t, hmi_remain_sec);
    sprintf(b, "%-7s", t);
    screen_write_vp_text_w(VP_P1_REMAIN_TIME, b);
    screen_set_icon(VP_P1_STEP2_ICON, IMG_STEP_PENDING);
    screen_set_icon(VP_P1_STEP3_ICON, IMG_STEP_PENDING);
    screen_set_icon(VP_P1_STEP4_ICON, IMG_STEP_PENDING);
}

/* ===== 页面2 ===== */
static void p2_full(void)
{
    char b[32], t[8];
    screen_write_vp_text(VP_P2_STATUS, "\x5B\x8C\x62\x10");
    screen_set_icon(VP_P2_SUCCESS_ICON, IMG_SUCCESS_VISIBLE);
    fmt_hm(t, p2_elapsed);
    sprintf(b, "%s", t);
    screen_write_vp_text_w(VP_P2_ELAPSED, b);
    screen_write_vp_text_w(VP_P2_BAT_ID, (p2_bat_id[0])?p2_bat_id:"----");
    sprintf(b, "%.2f", (double)p2_cost);
    screen_write_vp_text_w(VP_P2_COST, b);
}

static void page_full_refresh(void)
{
    switch (hmi_page) { case 0:p0_full();break; case 1:p1_full();break; case 2:p2_full();break; }
    hmi_need_full=false;
}

/* ===== 200ms ===== */
static void page_delta(void)
{
    if ((g_sys_tick-hmi_refresh)<REFRESH_MS) return;
    hmi_refresh=g_sys_tick; char b[32];
    switch (hmi_page) {
    case 0: {
        bms_data_t bms;
        (void)BMS_GetDataSnapshot(&bms);
        uint8_t cnt=0;
        if (bms.valid) for (uint8_t i=1;i<4;i++)   /* 只统计 2/3/4 号可用位，1/5 号不计数 */
            if (bms.voltages[i]>=BAT_PRESENT_MV) cnt++;
        screen_write_vp_value(VP_P0_BAT_VALUE, cnt);
        if (bms.valid) { float t=(float)bms.temperature/10.0f; sprintf(b,"%.1f C",(double)t); }
        else sprintf(b,"-- C");
        screen_write_vp_text_w(VP_P0_TEMP_VALUE, b);
        if (bms.valid && bms.fault==0) screen_set_icon(VP_P0_STATUS_LED, IMG_STATUS_GREEN);
        else if (bms.valid) screen_set_icon(VP_P0_STATUS_LED, IMG_STATUS_RED);
        /* 5个电池位: 电压 + 电量% */
        for (uint8_t i=0; i<5; i++) write_bat_slot(&bms, i);
    } break;
    case 1:
        if ((g_sys_tick-hmi_countdown)>=1000 && hmi_remain_sec>0) {
            hmi_countdown=g_sys_tick; hmi_remain_sec--;
            char t[8]; fmt_hm(t, hmi_remain_sec);
            sprintf(b,"%s",t);
            screen_write_vp_text_w(VP_P1_REMAIN_TIME, b);
        }
        break;
    }
}

/* ===== API ===== */
void HMI_Init(void)
{
    Screen_UART_Init();
    for (volatile uint32_t d=0; d<500000; d++) {}
    page_goto(0);
    uart3_request_data();
}
void HMI_UpdateStandby(void)
{
    if (hmi_need_full) page_full_refresh();
    else page_delta();
}
void HMI_HandleTouch(void)
{
    if(!g_screen_touch.fresh)return; g_screen_touch.fresh=false;
    switch(g_screen_touch.key_code){
    case KEY_START:if(hmi_page==0){page_goto(1);hmi_swap_start=g_sys_tick;hmi_remain_sec=SWAP_TOTAL_SEC;hmi_countdown=g_sys_tick;hmi_step_prev=HMI_STEP_LOCATING;if(!RTOS_SendMotionCmd(MOTION_CMD_AUTO_START)){Auto_Start();}}break;
    case KEY_STOP:if(hmi_page==1)HMI_EmergencyStop();break;
    case KEY_DONE:if(hmi_page==2)HMI_GoStandby();break;
    }
}

void HMI_SyncAutoState(auto_state_t s)
{
    if(hmi_page!=1)return;
    hmi_step_t ns; const char *d;
    switch(s){
    case ASTATE_SEND_BMS_REQ:case ASTATE_WAIT_BMS_RESP:case ASTATE_ANALYZE_BMS:
        ns=HMI_STEP_LOCATING; d="\x6B\x63\x57\x28\x78\x6E\x8B\xA4\x8F\x66\x8F\x86\x4F\x4D\x7F\x6E\x20\x26";break;
    case ASTATE_MOVE_XY_TO_PICKUP:case ASTATE_MOVE_Z_DOWN_PICKUP:case ASTATE_GRIP_PRE_DELAY:case ASTATE_GRIP_POST_DELAY:
    case ASTATE_MOVE_Z_UP_PICKUP:case ASTATE_MOVE_XY_TO_EMPTY_PARK:case ASTATE_MOVE_Z_DOWN_EMPTY_PARK:
    case ASTATE_RELEASE_PRE_DELAY:case ASTATE_RELEASE_POST_DELAY:case ASTATE_MOVE_Z_UP_AFTER_PARK:
        ns=HMI_STEP_REMOVING; d="\x6B\x63\x57\x28\x62\xC6\x53\x78\x65\xE7\x75\x35\x6C\x60\x20\x26";break;
    case ASTATE_MOVE_XY_TO_BEST:case ASTATE_MOVE_Z_DOWN_BEST:
    case ASTATE_GRIP3_PRE_DELAY:case ASTATE_GRIP3_POST_DELAY:case ASTATE_MOVE_Z_UP_AFTER_GRIP3:
    case ASTATE_MOVE_XY_TO_DELIVER:
        ns=HMI_STEP_INSTALLING;  d="\x6B\x63\x57\x28\x66\xF4\x63\x62\x65\xB0\x75\x35\x6C\x60\x20\x26";break;
    case ASTATE_MOVE_Z_DOWN_DELIVER:case ASTATE_RELEASE3_PRE_DELAY:
        ns=HMI_STEP_INSTALLING;  d="\x6B\x63\x57\x28\x66\xF4\x63\x62\x65\xB0\x75\x35\x6C\x60\x20\x26";break; /* Z下移放料仍显示"更换新电池" */
    case ASTATE_RELEASE3_POST_DELAY:
    case ASTATE_MOVE_Z_UP_AFTER_DELIVER:
        ns=HMI_STEP_CHECKING; d="\x6B\x63\x57\x28\x56\xDE\x58\x6B\x75\x35\x6C\x60\x20\x26";break; /* Z开始上升→切"回填" */
    /* 空电池回仓阶段：单独显示“正在回填空电池…” */
    case ASTATE_RETURN_EMPTY_BATTERY:case ASTATE_RETURN_MOVE_XY_TO_PARK:case ASTATE_RETURN_MOVE_Z_DOWN_PARK:
    case ASTATE_RETURN_GRIP_PRE_DELAY:case ASTATE_RETURN_GRIP_POST_DELAY:case ASTATE_RETURN_MOVE_Z_UP_PARK:
    case ASTATE_RETURN_MOVE_XY_TO_SLOT:case ASTATE_RETURN_MOVE_Z_DOWN_SLOT:case ASTATE_RETURN_RELEASE_PRE_DELAY:
    case ASTATE_RETURN_RELEASE_POST_DELAY:case ASTATE_RETURN_MOVE_Z_UP_80000:case ASTATE_RETURN_GRIP2_PRE_DELAY:
    case ASTATE_RETURN_GRIP2_POST_DELAY:case ASTATE_RETURN_MOVE_Z_DOWN_55000:case ASTATE_RETURN_MOVE_Z_UP_FINAL:
    case ASTATE_RETURN_RELEASE2_PRE_DELAY:case ASTATE_RETURN_RELEASE2_POST_DELAY:case ASTATE_RETURN_FINISH:
    case ASTATE_MOVE_XY_HOME_FINAL:
        ns=HMI_STEP_CHECKING; d="\x6B\x63\x57\x28\x56\xDE\x58\x6B\x7A\x7A\x75\x35\x6C\x60\x20\x26";break;
    default:return;
    }
    if(ns==hmi_step_prev)return;
    hmi_step_prev=ns;
    icon_step(VP_P1_STEP1_ICON, HMI_STEP_LOCATING, ns);
    icon_step(VP_P1_STEP2_ICON, HMI_STEP_REMOVING, ns);
    icon_step(VP_P1_STEP3_ICON, HMI_STEP_INSTALLING, ns);
    icon_step(VP_P1_STEP4_ICON, HMI_STEP_CHECKING, ns);
    screen_write_vp_text(VP_P1_STEP_DESC, d);
}

void HMI_ShowComplete(uint32_t es, const char *bid, float cost)
{
    p2_elapsed = es;
    strcpy(p2_bat_id, (bid&&bid[0])?bid:"----");
    p2_cost = cost;
    page_goto(2);
}

void HMI_EmergencyStop(void){ if(!RTOS_SendMotionCmd(MOTION_CMD_AUTO_STOP)){Auto_Stop();} hmi_remain_sec=0; page_goto(0);hmi_step_prev=HMI_STEP_IDLE; }
void HMI_GoStandby(void){ page_goto(0);hmi_step_prev=HMI_STEP_IDLE; }
uint8_t HMI_GetCurrentPage(void){ return hmi_page; }
