#include "bsp_automation.h"
#include <stdio.h>
#include "network/onenet.h"   /* 新增：云平台状态上报 */

/* ==================== 取料点坐标（按实际机械尺寸修改） ==================== */
#define PICKUP_X_MM   125.0f
#define PICKUP_Y_MM   150.0f
#define PICKUP_Z_MM   105.0f

/* ==================== 舵机延时（ms） ==================== */
#define SERVO_PRE_DELAY_MS   500
#define SERVO_POST_DELAY_MS  500

/* ==================== BMS 超时 ==================== */
#define BMS_TIMEOUT_MS  500
#define BMS_MAX_RETRY   3

/* ==================== 空位与健康阈值 ==================== */
#define BATMON_EMPTY_MV            1500U
#define BATMON_MIN_SWAP_MV         3650U   /* 换出新电池最低健康电压门槛 (~30%+ SOC) */
#define BATMON_MAX_TEMP_01C        450     /* 45.0°C 过温禁换 */
#define BATMON_MIN_TEMP_01C        0       /*  0.0°C 低温禁换 */
#define AUTO_STATE_TIMEOUT_MS      30000U  /* 单动作最大允许耗时 (30s 防卡死) */

/* ==================== 系统滴答（由 SysTick_Handler 递增） ==================== */
extern volatile uint32_t g_sys_tick;

/* ==================== 全局标志 ==================== */
volatile bool g_auto_run   = false;
volatile bool g_auto_estop = false;

/* ==================== 取料点结构体 ==================== */
static const battery_pos_t g_pickup_pos = {
    PICKUP_X_MM,
    PICKUP_Y_MM,
    PICKUP_Z_MM
};

/* ==================== 空电池专用停放位坐标（按实际机械尺寸修改） ==================== */
#define EMPTY_PARK_X_MM   50.0f   /* 空电池专用停放位 X 坐标 */
#define EMPTY_PARK_Y_MM   150.0f  /* 空电池专用停放位 Y 坐标 */
#define EMPTY_PARK_Z_MM   105.0f   /* 下降高度，默认与电池仓一致 */

static const battery_pos_t g_empty_park_pos = {
    EMPTY_PARK_X_MM,
    EMPTY_PARK_Y_MM,
    EMPTY_PARK_Z_MM
};

/* ==================== 内部变量 ==================== */
static auto_state_t state          = ASTATE_IDLE;
static uint8_t      best_cell      = 0;   /* 最佳电池索引（1-based） */
static uint8_t      bms_retry      = 0;
static uint32_t     bms_tick       = 0;
static uint32_t     servo_delay_tick = 0;

/* ==================== 辅助函数 ==================== */
static bool axis_is_idle(motor_axis_t *ax)
{
    return (!ax->running && !ax->move_active && !ax->homing);
}

static int32_t mm_to_target_steps(motor_axis_t *ax, float mm)
{
    return (int32_t)(mm * (float)ax->spr / ax->screw_lead);
}
/* 放在 mm_to_target_steps 下方，替换旧版 */
static void motor_z_move_rel(motor_axis_t *ax, int32_t delta_steps)
{
    /* 基于当前实际步数计算绝对目标（原子读取 64 位步数，防 32 位 MCU 撕裂） */
    int64_t target = Motor_Axis_GetPos(ax) + delta_steps;
    Motor_Axis_MoveTo(ax, target, ax->freq_hz);
}
/* ==================== 电池选择（过滤空仓/故障/温区异常后，优先选最高电量健康电芯） ==================== */
uint16_t Auto_FindBestCell(void)
{
    bms_data_t bms;
    if (!BMS_GetDataSnapshot(&bms)) return 0;
    if (bms.fault != 0) return 0;
    if ((bms.temperature > BATMON_MAX_TEMP_01C) || (bms.temperature < BATMON_MIN_TEMP_01C))
    {
        return 0;
    }

    uint8_t  best_idx = 0;
    uint16_t best_mv  = 0;

    for (uint8_t i = 1; i < 4; i++)
    {
        uint16_t mv = bms.voltages[i];
        if ((mv >= BATMON_MIN_SWAP_MV) && (mv > best_mv))
        {
            best_mv  = mv;
            best_idx = (uint8_t)(i + 1U);
        }
    }

    return best_idx;
}
uint8_t Auto_FindEmptySlot(void)
{
    bms_data_t bms;
    if (!BMS_GetDataSnapshot(&bms)) return 0;
    for (uint8_t i = 1; i < 4; i++)
    {
        if (bms.voltages[i] < BATMON_EMPTY_MV)   /* 低于 1500mV 视为空位 */
            return (uint8_t)(i + 1U);
    }
    return 0;
}

/* ==================== 初始化 ==================== */
void Auto_Init(void)
{
    state        = ASTATE_IDLE;
    g_auto_run   = false;
    g_auto_estop = false;
    bms_retry    = 0;
}

/* ==================== 启停 ==================== */
void Auto_Start(void)
{
    if (g_auto_run || g_charge_run) return;   /* 充电流程运行时禁止启动换电 */
    g_auto_estop = false;                     /* 清除空闲期间可能残留的急停锁存 */
    g_auto_run   = true;
    state        = ASTATE_SEND_BMS_REQ;
    /* 上报开始换电 */
    ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_START);
    printf("Auto: started\r\n");
    /* 安全措施：换电期间禁止充电，防止电池包端电压跳变引发保护 */
    uart3_force_chg_off();
}
void Auto_Stop(void)
{
    /* 立即在调用现场切断三轴硬件脉冲输出（不等 Task_Motion 5ms 周期/队列），同时置位急停标志 */
    Motor_Axis_Stop(&g_axis_x);
    Motor_Axis_Stop(&g_axis_y);
    Motor_Axis_Stop(&g_axis_z);
    g_auto_estop = true;
}

auto_state_t Auto_GetState(void)
{
    return state;
}

void Auto_Process(void)
{
    static auto_state_t s_last_state      = ASTATE_IDLE;
    static uint32_t     s_state_enter_ms  = 0U;

    if (g_auto_estop)
    {
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        Motor_Axis_Stop(&g_axis_z);
        /* 换电结束，恢复充电 MOS 的自动管理 */
        uart3_restore_chg_auto();
        g_auto_run   = false;
        g_auto_estop = false;
        state        = ASTATE_IDLE;
        s_last_state = ASTATE_IDLE;
        printf("ESTOP\r\n");
        return;
    }
    if (!g_auto_run && state != ASTATE_IDLE)
    {
        state        = ASTATE_IDLE;
        s_last_state = ASTATE_IDLE;
        return;
    }

    /* 单状态超时监督（防任一机械轴无进展卡死） */
    if (state != s_last_state)
    {
        s_last_state     = state;
        s_state_enter_ms = g_sys_tick;
    }
    else if ((state != ASTATE_IDLE) && (state != ASTATE_DONE) && (state != ASTATE_ERROR) &&
             ((uint32_t)(g_sys_tick - s_state_enter_ms) >= AUTO_STATE_TIMEOUT_MS))
    {
        printf("Auto: state %d timeout (>%lus), abort\r\n",
               (int)state, (unsigned long)(AUTO_STATE_TIMEOUT_MS / 1000U));
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        Motor_Axis_Stop(&g_axis_z);
        state = ASTATE_ERROR;
    }

    switch (state)
    {
    case ASTATE_IDLE:
        break;

    case ASTATE_SEND_BMS_REQ:
        bms_retry = 0;
        /* 发请求前先清旧 fresh 标志，杜绝消费 Task_BMS 20s 空闲轮询遗留的陈旧数据 */
        BMS_ClearFresh();
        uart3_request_data();
        bms_tick  = g_sys_tick;
        state     = ASTATE_WAIT_BMS_RESP;
        /* 上报：正在检测电池仓 */
        ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_SCAN);
        printf("Auto: BMS request sent\r\n");
        break;

    case ASTATE_WAIT_BMS_RESP:
        {
            bms_data_t fresh_snap;
            if (BMS_ConsumeFreshSnapshot(&fresh_snap))
            {
                best_cell = 0;
                state     = ASTATE_ANALYZE_BMS;
                break;
            }
        }
      
        if ((g_sys_tick - bms_tick) >= BMS_TIMEOUT_MS)
        {
            bms_retry++;
            if (bms_retry < BMS_MAX_RETRY)
            {
                uart3_request_data();
                bms_tick = g_sys_tick;
                printf("Auto: BMS retry %u/%u\r\n", bms_retry, BMS_MAX_RETRY);
            }
            else
            {
                printf("Auto: BMS timeout, abort\r\n");
                state = ASTATE_ERROR;
            }
        }
        break;

        case ASTATE_ANALYZE_BMS:
        /* 新流程：电池仓全部是满电电池，不再找空位；
         * 车上的旧（空）电池先放到专用停放位，最后再回填 best_cell 腾出的位置 */
        best_cell  = (uint8_t)Auto_FindBestCell();

        if (best_cell == 0)
        {
            printf("Auto: no valid cell found\r\n");
            state = ASTATE_ERROR;
            break;
        }

        printf("Auto: best=%u, moving to pickup\r\n", best_cell);
        {
            int32_t tx = mm_to_target_steps(&g_axis_x, g_pickup_pos.x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, g_pickup_pos.y_mm);
            if (!Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz))
            {
                printf("Auto: XY pickup rejected\r\n");
                state = ASTATE_ERROR;
                break;
            }
        }
        state = ASTATE_MOVE_XY_TO_PICKUP;
        break;
    case ASTATE_MOVE_XY_TO_PICKUP:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            int32_t tx = mm_to_target_steps(&g_axis_x, g_pickup_pos.x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, g_pickup_pos.y_mm);
            if ((Motor_Axis_GetPos(&g_axis_x) != tx) || (Motor_Axis_GetPos(&g_axis_y) != ty))
            {
                printf("Auto: XY pickup position mismatch, abort Z descent\r\n");
                state = ASTATE_ERROR;
                break;
            }
            int32_t tz = mm_to_target_steps(&g_axis_z, g_pickup_pos.z_mm);
            if (!Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz))
            {
                state = ASTATE_ERROR;
                break;
            }
            state = ASTATE_MOVE_Z_DOWN_PICKUP;
        }
        break;

    case ASTATE_MOVE_Z_DOWN_PICKUP:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_GRIP_PRE_DELAY;
        }
        break;

    case ASTATE_GRIP_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            Servo_Grip();
            /* 上报：正在取出旧电池 */
            ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_TAKE);
            printf("Auto: gripped\r\n");
            servo_delay_tick = g_sys_tick;
            state = ASTATE_GRIP_POST_DELAY;
        }
        break;

    case ASTATE_GRIP_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            motor_z_move_rel(&g_axis_z, -80000);   /* 夹紧后上升 8 万脉冲即可，不用回 0 */
            state = ASTATE_MOVE_Z_UP_PICKUP;
        }
        break;

    case ASTATE_MOVE_Z_UP_PICKUP:
        if (axis_is_idle(&g_axis_z))
        {
            /* 新流程：旧（空）电池放到专用停放位，而不是电池仓空位 */
            int32_t tx = mm_to_target_steps(&g_axis_x, g_empty_park_pos.x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, g_empty_park_pos.y_mm);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
            state = ASTATE_MOVE_XY_TO_EMPTY_PARK;
        }
        break;

    case ASTATE_MOVE_XY_TO_EMPTY_PARK:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            int32_t tz = mm_to_target_steps(&g_axis_z, g_empty_park_pos.z_mm);   /* 下降到专用停放位 */
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            state = ASTATE_MOVE_Z_DOWN_EMPTY_PARK;
        }
        break;

    case ASTATE_MOVE_Z_DOWN_EMPTY_PARK:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RELEASE_PRE_DELAY;
        }
        break;

    case ASTATE_RELEASE_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            Servo_Release();
            /* 上报：旧电池已取出 */
            ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_TAKEN);
            printf("Auto: released\r\n");
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RELEASE_POST_DELAY;
        }
        break;

    case ASTATE_RELEASE_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            /* 空电池放到专用停放位后，先上升 8 万脉冲，再移动 XY */
            motor_z_move_rel(&g_axis_z, -80000);
            state = ASTATE_MOVE_Z_UP_AFTER_PARK;
        }
        break;

    case ASTATE_MOVE_Z_UP_AFTER_PARK:
        if (axis_is_idle(&g_axis_z))
        {
            printf("Auto: empty battery parked, moving to best cell %u\r\n", best_cell);
            ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_INSTALL);
            const battery_pos_t *bp = &g_battery_pos[best_cell - 1];
            int32_t tx = mm_to_target_steps(&g_axis_x, bp->x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, bp->y_mm);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
            state = ASTATE_MOVE_XY_TO_BEST;
        }
        break;


    case ASTATE_MOVE_XY_TO_BEST:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            const battery_pos_t *bp = &g_battery_pos[best_cell - 1];
            int32_t tz = mm_to_target_steps(&g_axis_z, bp->z_mm);   /* 正方向 */
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            state = ASTATE_MOVE_Z_DOWN_BEST;
        }
        break;

    case ASTATE_MOVE_Z_DOWN_BEST:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_GRIP3_PRE_DELAY;
        }
        break;

    case ASTATE_GRIP3_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            Servo_Grip();
            printf("Auto: gripped best cell\r\n");
            servo_delay_tick = g_sys_tick;
            state = ASTATE_GRIP3_POST_DELAY;
        }
        break;

    /* ===== 夹紧后：Z + XY 同时移至取料点 ===== */
    case ASTATE_GRIP3_POST_DELAY:
    if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
    {
        /* 夹紧后上升 8 万脉冲即可，避免水平移动时碰撞 */
        motor_z_move_rel(&g_axis_z, -80000);
        state = ASTATE_MOVE_Z_UP_AFTER_GRIP3;
    }
    break;
		
		case ASTATE_MOVE_Z_UP_AFTER_GRIP3:
    if (axis_is_idle(&g_axis_z))
    {
        /* Z 已上升 8 万脉冲，安全移动 XY 到放料位置 */
        int32_t tx = mm_to_target_steps(&g_axis_x, g_pickup_pos.x_mm);
        int32_t ty = mm_to_target_steps(&g_axis_y, g_pickup_pos.y_mm);
        Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
        state = ASTATE_MOVE_XY_TO_DELIVER;
    }
    break;

    case ASTATE_MOVE_XY_TO_DELIVER:
    if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
    {
        /* XY 就位，下降 Z 到放料高度 */
        int32_t tz = mm_to_target_steps(&g_axis_z, g_pickup_pos.z_mm);
        Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
        state = ASTATE_MOVE_Z_DOWN_DELIVER;
    }
    break;

    case ASTATE_MOVE_Z_DOWN_DELIVER:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RELEASE3_PRE_DELAY;
        }
        break;

    case ASTATE_RELEASE3_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            Servo_Release();
            printf("Auto: released at pickup\r\n");
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RELEASE3_POST_DELAY;
        }
        break;

    /* ===== 松手后：Z 上升 8 万脉冲 ===== */
    case ASTATE_RELEASE3_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            /* 装车后上升 8 万脉冲即可，不用回 0 */
            motor_z_move_rel(&g_axis_z, -80000);
            state = ASTATE_MOVE_Z_UP_AFTER_DELIVER;
        }
        break;

    case ASTATE_MOVE_Z_UP_AFTER_DELIVER:
        if (axis_is_idle(&g_axis_z))
        {
            /* 新流程：Z 已上升 8 万脉冲，进入“空电池回仓”步骤 */
            printf("Auto: returning empty battery to warehouse...\r\n");
            ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_RETURN);
            state = ASTATE_RETURN_EMPTY_BATTERY;
        }
        break;

    /* =====================================================================
     * 空电池回仓：把专用停放位的空电池安回电池仓（best_cell 腾出的位置）
     *  进入时：Z 已上升 8 万脉冲，舵机已松开，最好电池已装到车上；
     *          best_cell 保存的是电池仓中刚取走最好电池的仓位(1-based)
     *  流程：XY→停放位 → Z降 → 夹紧 → Z升 → XY→best_cell仓位 → Z降 →
     *        松开放下 → Z升8万脉冲 → 夹紧 → 降5.5万脉冲(下压入仓) →
     *        Z升 → 松开 → 归位
     * ===================================================================== */
    case ASTATE_RETURN_EMPTY_BATTERY:
        /* 1) XY 移到专用停放位，准备夹起空电池 */
        {
            int32_t tx = mm_to_target_steps(&g_axis_x, g_empty_park_pos.x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, g_empty_park_pos.y_mm);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
        }
        state = ASTATE_RETURN_MOVE_XY_TO_PARK;
        break;

    case ASTATE_RETURN_MOVE_XY_TO_PARK:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            int32_t tz = mm_to_target_steps(&g_axis_z, g_empty_park_pos.z_mm);
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            state = ASTATE_RETURN_MOVE_Z_DOWN_PARK;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_DOWN_PARK:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_GRIP_PRE_DELAY;
        }
        break;

    case ASTATE_RETURN_GRIP_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            Servo_Grip();
            printf("Auto: gripped empty battery at park\r\n");
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_GRIP_POST_DELAY;
        }
        break;

    case ASTATE_RETURN_GRIP_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            motor_z_move_rel(&g_axis_z, -80000);   /* 夹紧后上升 8 万脉冲再动 XY */
            state = ASTATE_RETURN_MOVE_Z_UP_PARK;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_UP_PARK:
        if (axis_is_idle(&g_axis_z))
        {
            /* 2) XY 移到 best_cell 仓位（原来最好电池的位置） */
            const battery_pos_t *bp = &g_battery_pos[best_cell - 1];
            int32_t tx = mm_to_target_steps(&g_axis_x, bp->x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, bp->y_mm);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
            state = ASTATE_RETURN_MOVE_XY_TO_SLOT;
        }
        break;

    case ASTATE_RETURN_MOVE_XY_TO_SLOT:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            const battery_pos_t *bp = &g_battery_pos[best_cell - 1];
            int32_t tz = mm_to_target_steps(&g_axis_z, bp->z_mm);
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            state = ASTATE_RETURN_MOVE_Z_DOWN_SLOT;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_DOWN_SLOT:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_RELEASE_PRE_DELAY;
        }
        break;

    case ASTATE_RETURN_RELEASE_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            /* 3) 舵机松开，把空电池放到仓位 */
            Servo_Release();
            printf("Auto: empty battery released to slot %u\r\n", best_cell);
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_RELEASE_POST_DELAY;
        }
        break;

    case ASTATE_RETURN_RELEASE_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            /* 4) Z 上升 8 万脉冲 */
            motor_z_move_rel(&g_axis_z, -80000);
            state = ASTATE_RETURN_MOVE_Z_UP_80000;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_UP_80000:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_GRIP2_PRE_DELAY;
        }
        break;

    case ASTATE_RETURN_GRIP2_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            /* 5) 舵机夹紧，准备下压 */
            Servo_Grip();
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_GRIP2_POST_DELAY;
        }
        break;

    case ASTATE_RETURN_GRIP2_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            /* 6) Z 下降 5.5 万脉冲：下压入仓 */
            motor_z_move_rel(&g_axis_z, 55000);
            state = ASTATE_RETURN_MOVE_Z_DOWN_55000;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_DOWN_55000:
        if (axis_is_idle(&g_axis_z))
        {
            /* 7) Z 上升（回到顶部高度） */
            motor_z_move_rel(&g_axis_z, -80000);
            state = ASTATE_RETURN_MOVE_Z_UP_FINAL;
        }
        break;

    case ASTATE_RETURN_MOVE_Z_UP_FINAL:
        if (axis_is_idle(&g_axis_z))
        {
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_RELEASE2_PRE_DELAY;
        }
        break;

    case ASTATE_RETURN_RELEASE2_PRE_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_PRE_DELAY_MS)
        {
            /* 8) 松开舵机 */
            Servo_Release();
            printf("Auto: empty battery seated in slot %u\r\n", best_cell);
            servo_delay_tick = g_sys_tick;
            state = ASTATE_RETURN_RELEASE2_POST_DELAY;
        }
        break;

    case ASTATE_RETURN_RELEASE2_POST_DELAY:
        if ((g_sys_tick - servo_delay_tick) >= SERVO_POST_DELAY_MS)
        {
            /* 9) 归位：先 Z 回零 */
            Motor_Axis_MoveTo(&g_axis_z, 0, g_axis_z.freq_hz);
            state = ASTATE_RETURN_FINISH;
        }
        break;

    case ASTATE_RETURN_FINISH:
        if (axis_is_idle(&g_axis_z))
        {
            /* 10) XY 回零，整个换电流程结束 */
            Motor_Axis_MoveXY_Sync(0, 0, g_axis_x.freq_hz);
            state = ASTATE_MOVE_XY_HOME_FINAL;
        }
        break;

    case ASTATE_MOVE_XY_HOME_FINAL:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            printf("Auto: Full cycle done\r\n");
            state = ASTATE_DONE;
        }
        break;

    case ASTATE_DONE:
				/* 恢复 BMS 充电功能 */
				uart3_restore_chg_auto();
        /* 换电完成：请求一次 BMS 数据，刷新串口屏电池显示 */
        uart3_request_data();
        /* 上报换电成功 */
        ONENET_SetSwapStatus(SWAP_STATUS_OK, MSG_DONE);
        BATMON_Check();          
        g_auto_run = false;
        state      = ASTATE_IDLE;
        break;

    case ASTATE_ERROR:
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        Motor_Axis_Stop(&g_axis_z);
        /* 异常中止后释放 RA2E1 禁充锁存（RA2E1 仍受 OV/OT/UT/OCD/SCD 硬件与策略保护） */
        uart3_restore_chg_auto();
        /* 上报换电失败 */
        ONENET_SetSwapStatus(SWAP_STATUS_FAIL, MSG_FAIL);
        g_auto_run = false;
        state      = ASTATE_IDLE;
        printf("Auto: Error, stopped\r\n");
        break;

    default:
        break;
    }
}
