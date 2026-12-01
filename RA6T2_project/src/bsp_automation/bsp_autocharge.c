#include "bsp_autocharge.h"


/* ==================== 充电站坐标（复用取料点） ==================== */
#define CHARGE_X_MM  125.0f
#define CHARGE_Y_MM  150.0f
#define CHARGE_Z_MM  105.0f

/* ==================== 延时 / 超时 ==================== */
#define AUTOCHARGE_SERVO_PRE_MS   500
#define AUTOCHARGE_SERVO_POST_MS  500
#define AUTOCHARGE_BMS_TIMEOUT_MS 500
#define AUTOCHARGE_BMS_MAX_RETRY  3

extern volatile uint32_t g_sys_tick;

/* 状态枚举 */
typedef enum {
    CST_IDLE = 0,
    CST_SEND_BMS_REQ,
    CST_WAIT_BMS_RESP,
    CST_ANALYZE,
    CST_MOVE_XY_TO_CELL,
    CST_MOVE_Z_DOWN,
    CST_GRIP_PRE_DELAY,
    CST_GRIP_POST_DELAY,
    CST_MOVE_Z_UP,
    CST_MOVE_XY_TO_CHARGE,
    CST_MOVE_Z_DOWN2,
    CST_RELEASE_PRE_DELAY,
    CST_RELEASE_POST_DELAY,
    CST_MOVE_Z_UP2,
    CST_MOVE_XY_HOME,
    CST_MOVE_Z_HOME,
    CST_DONE,
    CST_ERROR
} autocharge_state_t;

/* 内部变量 */
bool                 g_charge_run   = false;
static bool          g_charge_estop = false;
static autocharge_state_t cstate    = CST_IDLE;
static uint8_t       target_cell    = 0;
static uint8_t       bms_retry      = 0;
static uint32_t      bms_tick       = 0;
static uint32_t      servo_tick     = 0;

/* 辅助函数 */
static bool axis_is_idle(motor_axis_t *ax)
{
    return (!ax->running && !ax->move_active && !ax->homing);
}

static int32_t mm_to_target_steps(motor_axis_t *ax, float mm)
{
    return (int32_t)(mm * (float)ax->spr / ax->screw_lead);
}

/* 查找低电量电池（非空且低于 LOW 阈值），选电压最低的，相同取最靠前 */
uint8_t AutoCharge_FindLowCell(void)
{
    if (!g_bms_data.valid) return 0;

    uint8_t  best_idx = 0;
    uint16_t best_mv  = 0xFFFF;
    bool     found    = false;

    for (uint8_t i = 1; i < 4; i++)
    {
        uint16_t mv = g_bms_data.voltages[i];
        if (mv < BATMON_EMPTY_MV) continue;          /* 空位跳过 */
        if (mv >= BATMON_LOW_VOLTAGE_MV) continue;   /* 非低电量跳过 */

        if (mv < best_mv)
        {
            best_mv  = mv;
            best_idx = i + 1;
            found    = true;
        }
    }
    return found ? best_idx : 0;
}

/* 初始化 */
void AutoCharge_Init(void)
{
    cstate         = CST_IDLE;
    g_charge_run   = false;
    g_charge_estop = false;
}

/* 启动 / 停止 */
void AutoCharge_Start(void)
{
    if (g_charge_run) return;
    if (g_auto_run)   return;      /* 自动换电运行中，禁止 */

    g_charge_run = true;
    cstate       = CST_SEND_BMS_REQ;
    printf("Charge: started\r\n");
}

void AutoCharge_Stop(void)
{
    g_charge_estop = true;
}

/* 状态机 */
void AutoCharge_Process(void)
{
    if (g_charge_estop)
    {
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        Motor_Axis_Stop(&g_axis_z);
        g_charge_run   = false;
        g_charge_estop = false;
        cstate         = CST_IDLE;
        printf("Charge ESTOP\r\n");
        return;
    }

    if (!g_charge_run && cstate != CST_IDLE)
    {
        cstate = CST_IDLE;
        return;
    }

    switch (cstate)
    {
    case CST_IDLE: break;

    case CST_SEND_BMS_REQ:
        bms_retry = 0;
        g_bms_data.fresh = false;
        uart3_request_data();
        bms_tick = g_sys_tick;
        cstate   = CST_WAIT_BMS_RESP;
        printf("Charge: BMS request sent\r\n");
        break;

    case CST_WAIT_BMS_RESP:
        if (g_bms_data.fresh)
        {
            g_bms_data.fresh = false;
            cstate = CST_ANALYZE;
            break;
        }
        if ((g_sys_tick - bms_tick) >= AUTOCHARGE_BMS_TIMEOUT_MS)
        {
            bms_retry++;
            if (bms_retry < AUTOCHARGE_BMS_MAX_RETRY)
            {
                uart3_request_data();
                bms_tick = g_sys_tick;
                printf("Charge: BMS retry %u/%u\r\n", bms_retry, AUTOCHARGE_BMS_MAX_RETRY);
            }
            else
            {
                printf("Charge: BMS timeout, abort\r\n");
                cstate = CST_ERROR;
            }
        }
        break;

    case CST_ANALYZE:
        target_cell = AutoCharge_FindLowCell();
        if (target_cell == 0)
        {
            printf("Charge: no low battery found\r\n");
            cstate = CST_ERROR;
            break;
        }
        printf("Charge: target = %u, moving\r\n", target_cell);
        {
            const battery_pos_t *bp = &g_battery_pos[target_cell - 1];
            int32_t tx = mm_to_target_steps(&g_axis_x, bp->x_mm);
            int32_t ty = mm_to_target_steps(&g_axis_y, bp->y_mm);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
        }
        cstate = CST_MOVE_XY_TO_CELL;
        break;

    case CST_MOVE_XY_TO_CELL:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            const battery_pos_t *bp = &g_battery_pos[target_cell - 1];
            int32_t tz = mm_to_target_steps(&g_axis_z, bp->z_mm);
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            cstate = CST_MOVE_Z_DOWN;
        }
        break;

    case CST_MOVE_Z_DOWN:
        if (axis_is_idle(&g_axis_z))
        {
            servo_tick = g_sys_tick;
            cstate = CST_GRIP_PRE_DELAY;
        }
        break;

    case CST_GRIP_PRE_DELAY:
        if ((g_sys_tick - servo_tick) >= AUTOCHARGE_SERVO_PRE_MS)
        {
            Servo_Grip();
            printf("Charge: gripped\r\n");
            servo_tick = g_sys_tick;
            cstate = CST_GRIP_POST_DELAY;
        }
        break;

    case CST_GRIP_POST_DELAY:
        if ((g_sys_tick - servo_tick) >= AUTOCHARGE_SERVO_POST_MS)
        {
            Motor_Axis_MoveTo(&g_axis_z, 0, g_axis_z.freq_hz);
            cstate = CST_MOVE_Z_UP;
        }
        break;

    case CST_MOVE_Z_UP:
        if (axis_is_idle(&g_axis_z))
        {
            int32_t tx = mm_to_target_steps(&g_axis_x, CHARGE_X_MM);
            int32_t ty = mm_to_target_steps(&g_axis_y, CHARGE_Y_MM);
            Motor_Axis_MoveXY_Sync(tx, ty, g_axis_x.freq_hz);
            cstate = CST_MOVE_XY_TO_CHARGE;
        }
        break;

    case CST_MOVE_XY_TO_CHARGE:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            int32_t tz = mm_to_target_steps(&g_axis_z, CHARGE_Z_MM);
            Motor_Axis_MoveTo(&g_axis_z, tz, g_axis_z.freq_hz);
            cstate = CST_MOVE_Z_DOWN2;
        }
        break;

    case CST_MOVE_Z_DOWN2:
        if (axis_is_idle(&g_axis_z))
        {
            servo_tick = g_sys_tick;
            cstate = CST_RELEASE_PRE_DELAY;
        }
        break;

    case CST_RELEASE_PRE_DELAY:
        if ((g_sys_tick - servo_tick) >= AUTOCHARGE_SERVO_PRE_MS)
        {
            Servo_Release();
            printf("Charge: released\r\n");
            servo_tick = g_sys_tick;
            cstate = CST_RELEASE_POST_DELAY;
        }
        break;

    case CST_RELEASE_POST_DELAY:
        if ((g_sys_tick - servo_tick) >= AUTOCHARGE_SERVO_POST_MS)
        {
            Motor_Axis_MoveTo(&g_axis_z, 0, g_axis_z.freq_hz);
            cstate = CST_MOVE_Z_UP2;
        }
        break;

    case CST_MOVE_Z_UP2:
        if (axis_is_idle(&g_axis_z))
        {
            Motor_Axis_MoveXY_Sync(0, 0, g_axis_x.freq_hz);
            cstate = CST_MOVE_XY_HOME;
        }
        break;

    case CST_MOVE_XY_HOME:
        if (axis_is_idle(&g_axis_x) && axis_is_idle(&g_axis_y))
        {
            Motor_Axis_MoveTo(&g_axis_z, 0, g_axis_z.freq_hz);
            cstate = CST_MOVE_Z_HOME;
        }
        break;

    case CST_MOVE_Z_HOME:
        if (axis_is_idle(&g_axis_z))
        {
            printf("Charge: cycle done\r\n");
            cstate = CST_DONE;
        }
        break;

    case CST_DONE:
        g_charge_run = false;
        cstate       = CST_IDLE;
        break;

    case CST_ERROR:
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        Motor_Axis_Stop(&g_axis_z);
        g_charge_run = false;
        cstate       = CST_IDLE;
        printf("Charge: error, stopped\r\n");
        break;

    default: break;
    }
}