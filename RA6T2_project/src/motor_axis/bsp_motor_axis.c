#include "bsp_motor_axis.h"

/* ========== 引脚表 ========== */
#define X_EN_PIN    BSP_IO_PORT_13_PIN_12
#define X_DIR_PIN   BSP_IO_PORT_14_PIN_10
#define Y_EN_PIN    BSP_IO_PORT_13_PIN_02
#define Y_DIR_PIN   BSP_IO_PORT_14_PIN_11
#define Z_EN_PIN    BSP_IO_PORT_12_PIN_08
#define Z_DIR_PIN   BSP_IO_PORT_14_PIN_12

#define FREQ_INIT   9600


/* ========== 轴实例 ========== */
motor_axis_t g_axis_x = {
    .p_ctrl = &x_step_pwm_ctrl, .p_cfg = (const timer_cfg_t *)&x_step_pwm_cfg,
    .en_pin = X_EN_PIN, .dir_pin = X_DIR_PIN,
    .step_angle = 1.8f, .micro_step = DEFAULT_MICRO_STEP,
    .screw_lead = DEFAULT_SCREW_LEAD_X, .screw_total_length = DEFAULT_SCREW_TOTAL_X,
    .name = "X"
};
motor_axis_t g_axis_y = {
    .p_ctrl = &y_step_pwm_ctrl, .p_cfg = (const timer_cfg_t *)&y_step_pwm_cfg,
    .en_pin = Y_EN_PIN, .dir_pin = Y_DIR_PIN,
    .step_angle = 1.8f, .micro_step = DEFAULT_MICRO_STEP,
    .screw_lead = DEFAULT_SCREW_LEAD_Y, .screw_total_length = DEFAULT_SCREW_TOTAL_Y,
    .name = "Y"
};
motor_axis_t g_axis_z = {
    .p_ctrl = &z_step_pwm_ctrl, .p_cfg = (const timer_cfg_t *)&z_step_pwm_cfg,
    .en_pin = Z_EN_PIN, .dir_pin = Z_DIR_PIN,
    .step_angle = 1.8f, .micro_step = DEFAULT_MICRO_STEP,
    .screw_lead = DEFAULT_SCREW_LEAD_Z, .screw_total_length = DEFAULT_SCREW_TOTAL_Z,
    .name = "Z"
};

/* ========== S 曲线表 ========== */
/* ========== 严格单调 256 点 5 次多项式 S 曲线 Q15 表 (10t^3-15t^4+6t^5, 0..32768) ========== */
static const uint16_t s_curve_q15[256] = {
        0U,     0U,     0U,     1U,     1U,     2U,     4U,     7U,
       10U,    14U,    19U,    25U,    32U,    40U,    50U,    61U,
       74U,    88U,   103U,   121U,   140U,   161U,   184U,   209U,
      236U,   265U,   296U,   330U,   366U,   403U,   444U,   487U,
      532U,   579U,   630U,   682U,   738U,   796U,   856U,   920U,
      986U,  1055U,  1126U,  1201U,  1278U,  1358U,  1441U,  1526U,
     1615U,  1706U,  1801U,  1898U,  1998U,  2101U,  2207U,  2316U,
     2428U,  2542U,  2660U,  2780U,  2904U,  3030U,  3159U,  3291U,
     3426U,  3564U,  3704U,  3847U,  3993U,  4142U,  4294U,  4448U,
     4605U,  4765U,  4927U,  5092U,  5259U,  5429U,  5602U,  5777U,
     5954U,  6134U,  6316U,  6501U,  6688U,  6877U,  7069U,  7262U,
     7458U,  7656U,  7856U,  8058U,  8262U,  8468U,  8676U,  8886U,
     9098U,  9311U,  9526U,  9742U,  9961U, 10181U, 10402U, 10625U,
    10849U, 11074U, 11301U, 11529U, 11758U, 11989U, 12220U, 12453U,
    12686U, 12920U, 13156U, 13391U, 13628U, 13866U, 14104U, 14342U,
    14581U, 14821U, 15060U, 15301U, 15541U, 15782U, 16023U, 16264U,
    16504U, 16745U, 16986U, 17227U, 17467U, 17708U, 17947U, 18187U,
    18426U, 18664U, 18902U, 19140U, 19377U, 19612U, 19848U, 20082U,
    20315U, 20548U, 20779U, 21010U, 21239U, 21467U, 21694U, 21919U,
    22143U, 22366U, 22587U, 22807U, 23026U, 23242U, 23457U, 23670U,
    23882U, 24092U, 24300U, 24506U, 24710U, 24912U, 25112U, 25310U,
    25506U, 25699U, 25891U, 26080U, 26267U, 26452U, 26634U, 26814U,
    26991U, 27166U, 27339U, 27509U, 27676U, 27841U, 28003U, 28163U,
    28320U, 28474U, 28626U, 28775U, 28921U, 29064U, 29204U, 29342U,
    29477U, 29609U, 29738U, 29864U, 29988U, 30108U, 30226U, 30340U,
    30452U, 30561U, 30667U, 30770U, 30870U, 30967U, 31062U, 31153U,
    31242U, 31327U, 31410U, 31490U, 31567U, 31642U, 31713U, 31782U,
    31848U, 31912U, 31972U, 32030U, 32086U, 32138U, 32189U, 32236U,
    32281U, 32324U, 32365U, 32402U, 32438U, 32472U, 32503U, 32532U,
    32559U, 32584U, 32607U, 32628U, 32647U, 32665U, 32680U, 32694U,
    32707U, 32718U, 32728U, 32736U, 32743U, 32749U, 32754U, 32758U,
    32761U, 32764U, 32766U, 32767U, 32767U, 32768U, 32768U, 32768U
};
#define S_CURVE_LEN  (sizeof(s_curve_q15) / sizeof(s_curve_q15[0]))
/* ========== 内部 ========== */
static void recalc_spr(motor_axis_t *axis)
{
    axis->spr = (uint32_t)((360.0f / axis->step_angle) * axis->micro_step);
}

static uint32_t mm_to_steps(motor_axis_t *axis, float mm)
{
    return (uint32_t)(mm * (float)axis->spr / axis->screw_lead);
}

static uint32_t total_steps_limit(motor_axis_t *axis)
{
    return mm_to_steps(axis, axis->screw_total_length);
}

/* ========== API ========== */


void Motor_Axis_Init(motor_axis_t *axis)
{
    if (axis == NULL) return;
    R_GPT_Open(axis->p_ctrl, axis->p_cfg);
    recalc_spr(axis);
    axis->max_steps_limit = total_steps_limit(axis);

    Motor_Axis_SetFreq(axis, FREQ_INIT);
    Motor_Axis_Stop(axis);
    Motor_Axis_SetDir(axis, true);
    Motor_Axis_Enable(axis);

    axis->running         = false;
    axis->limit_enabled   = true;
    axis->move_active     = false;
    axis->pos_steps       = 0;
    axis->homing          = false;
    axis->saved_direction = true;
    axis->saved_freq_hz   = FREQ_INIT;
    axis->accelerating    = false;
    axis->decelerating    = false;
    axis->accel_steps     = S_CURVE_LEN;
}

void Motor_Axis_Start(motor_axis_t *axis)
{
    if (axis == NULL) return;
    if (axis->limit_enabled && Motor_Axis_IsAtLimit(axis)) return;
    /* 先置位 running 再开启定时器与脉冲输出，避免首脉冲未计步竞态 */
    axis->running = true;
    R_GPT_OutputEnable((timer_ctrl_t *)axis->p_ctrl, GPT_IO_PIN_GTIOCB);
    R_GPT_Start(axis->p_ctrl);
}

void Motor_Axis_Stop(motor_axis_t *axis)
{
    if (axis == NULL) return;
    R_GPT_OutputDisable((timer_ctrl_t *)axis->p_ctrl, GPT_IO_PIN_GTIOCB);
    /* 同时停掉 GPT 定时器，彻底消除空闲状态下优先级 2 高频空转中断风暴 */
    R_GPT_Stop(axis->p_ctrl);
    axis->running      = false;
    if (axis->move_active) {
        axis->freq_hz = axis->move_target_freq;    /* 恢复设定频率 */
    }
    axis->move_active  = false;
    axis->accelerating = false;
    axis->decelerating = false;
    /* 外部急停打断回零时，立即恢复软限位与 homing 状态，防止后续误禁用限位 */
    if (axis->homing) {
        axis->homing        = false;
        axis->limit_enabled = true;
    }
}

void Motor_Axis_SetFreq(motor_axis_t *axis, uint32_t freq_hz)
{
    if (axis == NULL) return;
    if (freq_hz < PULSE_MIN_FREQUENCY) freq_hz = PULSE_MIN_FREQUENCY;
    if (freq_hz > PULSE_MAX_FREQUENCY) freq_hz = PULSE_MAX_FREQUENCY;
    axis->freq_hz = freq_hz;
    R_GPT_PeriodSet(axis->p_ctrl, Freq_To_Period(freq_hz));
}

void Motor_Axis_SetDir(motor_axis_t *axis, bool cw)
{
    if (axis == NULL) return;
    if (axis->limit_enabled) {
        int64_t pos = Motor_Axis_GetPos(axis);
        if (cw  && pos >= (int64_t)axis->max_steps_limit) return;
        if (!cw && pos <= 0) return;
    }
    axis->direction = cw;
    R_IOPORT_PinWrite(&g_ioport_ctrl, axis->dir_pin,
                      cw ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

void Motor_Axis_ToggleDir(motor_axis_t *axis)
{
    if (axis) Motor_Axis_SetDir(axis, !axis->direction);
}

void Motor_Axis_Enable(motor_axis_t *axis)
{
    if (axis) R_IOPORT_PinWrite(&g_ioport_ctrl, axis->en_pin, BSP_IO_LEVEL_LOW);
}

void Motor_Axis_Disable(motor_axis_t *axis)
{
    if (axis) R_IOPORT_PinWrite(&g_ioport_ctrl, axis->en_pin, BSP_IO_LEVEL_HIGH);
}

/* ========== 复位 ========== */
void Motor_Axis_ResetPos(motor_axis_t *axis)
{
    if (axis == NULL) return;
    int64_t cur_pos = Motor_Axis_GetPos(axis);
    if (cur_pos <= 0) {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        axis->pos_steps = 0;
        __set_PRIMASK(pm);
        axis->homing = false;
        return;
    }
    if (axis->homing) return;

    /* 保存当前状态，复位完成后恢复 */
    axis->saved_direction = axis->direction;
    axis->saved_freq_hz   = axis->freq_hz;

    Motor_Axis_Stop(axis);

    /* 在 Stop 之后关闭软限位并置位 homing，利用 MoveRel 的加减速算法回零 */
    axis->limit_enabled   = false;
    int32_t steps_back    = -(int32_t)Motor_Axis_GetPos(axis);
    axis->homing          = true;            /* 标记复位中，axis_is_idle() 会等待 */
    if (!Motor_Axis_MoveRel(axis, steps_back, HOMING_FREQ_HZ)) {
        axis->homing        = false;
        axis->limit_enabled = true;
    }
}

bool Motor_Axis_IsAtLimit(motor_axis_t *axis)
{
    if (axis == NULL || !axis->limit_enabled) return false;
    int64_t pos = Motor_Axis_GetPos(axis);
    if (axis->direction) return (pos >= (int64_t)axis->max_steps_limit);
    else                 return (pos <= 0);
}

/* ========== 定长移动（支持短行程自适应加减速，返回是否成功接单） ========== */
static bool motor_axis_move_rel_ex(motor_axis_t *axis, int32_t steps, uint32_t freq_hz, uint32_t max_accel_steps)
{
    if (axis == NULL) return false;
    if (steps == 0)   return true;
    if (axis->running) return false;

    int64_t cur_pos = Motor_Axis_GetPos(axis);
    int64_t target  = cur_pos + steps;
    if (axis->limit_enabled) {
        if (target < 0) return false;
        if (target > (int64_t)axis->max_steps_limit) return false;
    }

    uint32_t abs_steps = (steps > 0) ? (uint32_t)steps : (uint32_t)(-steps);
    uint32_t half_steps = abs_steps / 2U;
    uint32_t eff_accel = max_accel_steps;
    if (eff_accel > S_CURVE_LEN) eff_accel = S_CURVE_LEN;
    if (eff_accel > half_steps)  eff_accel = half_steps;

    axis->target_pos_steps = target;
    axis->move_active      = true;

    if (freq_hz < PULSE_MIN_FREQUENCY) freq_hz = PULSE_MIN_FREQUENCY;
    if (freq_hz > PULSE_MAX_FREQUENCY) freq_hz = PULSE_MAX_FREQUENCY;
    axis->move_target_freq = freq_hz;
    axis->accel_steps      = eff_accel;

    axis->accelerating = (eff_accel > 0U);
    axis->decelerating = false;
    axis->accel_count  = 0U;
    axis->decel_count  = 0U;

    Motor_Axis_SetDir(axis, (steps > 0));
    Motor_Axis_SetFreq(axis, PULSE_MIN_FREQUENCY);
    Motor_Axis_Start(axis);
    return axis->running;
}

bool Motor_Axis_MoveRel(motor_axis_t *axis, int32_t steps, uint32_t freq_hz)
{
    return motor_axis_move_rel_ex(axis, steps, freq_hz, S_CURVE_LEN);
}

int64_t Motor_Axis_GetPos(const motor_axis_t *axis)
{
    if (axis == NULL) return 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int64_t pos = axis->pos_steps;
    __set_PRIMASK(primask);
    return pos;
}

bool Motor_Axis_MoveTo(motor_axis_t *axis, int64_t pos, uint32_t freq_hz)
{
    if (axis == NULL) return false;
    return Motor_Axis_MoveRel(axis, (int32_t)(pos - Motor_Axis_GetPos(axis)), freq_hz);
}

/* ========== XY 同步加减速规划（预检双轴约束 + 同步缩放频率与加减速步数） ========== */
bool Motor_Axis_MoveXY_Sync(int64_t target_x, int64_t target_y, uint32_t max_freq_hz)
{
    if (g_axis_x.running || g_axis_y.running) return false;
    if (g_axis_x.limit_enabled && (target_x < 0 || target_x > (int64_t)g_axis_x.max_steps_limit)) return false;
    if (g_axis_y.limit_enabled && (target_y < 0 || target_y > (int64_t)g_axis_y.max_steps_limit)) return false;

    int64_t  cur_x = Motor_Axis_GetPos(&g_axis_x);
    int64_t  cur_y = Motor_Axis_GetPos(&g_axis_y);
    int64_t  dx    = target_x - cur_x;
    int64_t  dy    = target_y - cur_y;
    uint64_t adx   = (dx >= 0) ? (uint64_t)dx : (uint64_t)(-dx);
    uint64_t ady   = (dy >= 0) ? (uint64_t)dy : (uint64_t)(-dy);

    if (max_freq_hz < PULSE_MIN_FREQUENCY) max_freq_hz = PULSE_MIN_FREQUENCY;
    if (max_freq_hz > PULSE_MAX_FREQUENCY) max_freq_hz = PULSE_MAX_FREQUENCY;

    uint32_t fx = max_freq_hz, fy = max_freq_hz;
    uint32_t ax = S_CURVE_LEN, ay = S_CURVE_LEN;

    if ((adx > 0ULL) && (ady > 0ULL))
    {
        if (adx > ady)
        {
            fy = (uint32_t)((ady * (uint64_t)max_freq_hz) / adx);
            if (fy < PULSE_MIN_FREQUENCY) fy = PULSE_MIN_FREQUENCY;
            ay = (uint32_t)((ady * (uint64_t)S_CURVE_LEN) / adx);
            if (ay < 1U) ay = 1U;
        }
        else if (ady > adx)
        {
            fx = (uint32_t)((adx * (uint64_t)max_freq_hz) / ady);
            if (fx < PULSE_MIN_FREQUENCY) fx = PULSE_MIN_FREQUENCY;
            ax = (uint32_t)((adx * (uint64_t)S_CURVE_LEN) / ady);
            if (ax < 1U) ax = 1U;
        }
    }

    bool ok_x = (dx == 0) ? true : motor_axis_move_rel_ex(&g_axis_x, (int32_t)dx, fx, ax);
    bool ok_y = (dy == 0) ? true : motor_axis_move_rel_ex(&g_axis_y, (int32_t)dy, fy, ay);
    if (!ok_x || !ok_y)
    {
        Motor_Axis_Stop(&g_axis_x);
        Motor_Axis_Stop(&g_axis_y);
        return false;
    }
    return true;
}

/* ========== GPT 回调（纯整数 Q15 查表 + 整型限位，零 FPU 指令） ========== */
static void axis_tick(motor_axis_t *axis)
{
    uint32_t remaining;

    if (axis == NULL || !axis->running) return;

    uint32_t acc_len = axis->accel_steps;

    /* 加速段（严格单调 Q15 查表，支持短行程缩比映射） */
    if (axis->accelerating) {
        if (axis->accel_count < acc_len) {
            uint32_t idx  = (acc_len > 1U) ? ((axis->accel_count * (S_CURVE_LEN - 1U)) / (acc_len - 1U)) : (S_CURVE_LEN - 1U);
            uint32_t diff = axis->move_target_freq - PULSE_MIN_FREQUENCY;
            uint32_t freq = PULSE_MIN_FREQUENCY + ((diff * (uint32_t)s_curve_q15[idx]) >> 15U);
            Motor_Axis_SetFreq(axis, freq);
            axis->accel_count++;
        } else {
            axis->accelerating = false;
            Motor_Axis_SetFreq(axis, axis->move_target_freq);
        }
    }

    /* 减速段（严格单调 Q15 反序查表） */
    if (axis->decelerating) {
        if (axis->decel_count < acc_len) {
            uint32_t idx  = (acc_len > 1U) ? ((axis->decel_count * (S_CURVE_LEN - 1U)) / (acc_len - 1U)) : (S_CURVE_LEN - 1U);
            uint32_t diff = axis->move_target_freq - PULSE_MIN_FREQUENCY;
            uint32_t freq = PULSE_MIN_FREQUENCY + ((diff * (uint32_t)s_curve_q15[(S_CURVE_LEN - 1U) - idx]) >> 15U);
            Motor_Axis_SetFreq(axis, freq);
            axis->decel_count++;
        } else {
            axis->decelerating = false;
        }
    }

    /* 位置更新 */
    if (axis->direction) axis->pos_steps++;
    else                 axis->pos_steps--;

    /* 减速触发（短行程 accel_steps <= half_steps，保证加速完立刻衔接减速无硬刹） */
    if (axis->move_active && !axis->decelerating && !axis->accelerating && (acc_len > 0U)) {
        if (axis->direction) {
            remaining = (uint32_t)(axis->target_pos_steps - axis->pos_steps);
        } else {
            remaining = (uint32_t)(axis->pos_steps - axis->target_pos_steps);
        }
        if (remaining <= acc_len) {
            axis->decelerating = true;
            axis->decel_count  = 0U;
        }
    }
    /* 定长移动到位 */
    if (axis->move_active && axis->pos_steps == axis->target_pos_steps) {
        bool was_homing = axis->homing;
        Motor_Axis_Stop(axis);
        if (was_homing) {
            axis->pos_steps = 0;
            Motor_Axis_SetDir(axis, axis->saved_direction);
            Motor_Axis_SetFreq(axis, axis->saved_freq_hz);
        }
        return;
    }

    /* 限位保护（ISR 内直接读整型，零浮点且无需重复开关 PRIMASK） */
    if (axis->limit_enabled) {
        bool at_limit = axis->direction ? (axis->pos_steps >= (int64_t)axis->max_steps_limit)
                                        : (axis->pos_steps <= 0);
        if (at_limit) {
            Motor_Axis_Stop(axis);
        }
    }
}

void x_gpt_callback(timer_callback_args_t *p_args) { (void)p_args; axis_tick(&g_axis_x); }
void y_gpt_callback(timer_callback_args_t *p_args) { (void)p_args; axis_tick(&g_axis_y); }
void z_gpt_callback(timer_callback_args_t *p_args) { (void)p_args; axis_tick(&g_axis_z); }