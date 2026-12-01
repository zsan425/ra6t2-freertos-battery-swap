#ifndef __BSP_MOTOR_AXIS_H__
#define __BSP_MOTOR_AXIS_H__

#include "hal_data.h"
#include <stdbool.h>

/* ========== 用户参数 ========== */
#define DEFAULT_MICRO_STEP      16

#define DEFAULT_SCREW_LEAD_Y     4.0f
#define DEFAULT_SCREW_TOTAL_Y    200.0f

#define DEFAULT_SCREW_LEAD_X     4.0f
#define DEFAULT_SCREW_TOTAL_X    132.5f

#define DEFAULT_SCREW_LEAD_Z      2.0f
#define DEFAULT_SCREW_TOTAL_Z     105.0f

#define PULSE_MAX_FREQUENCY     16000
#define PULSE_MIN_FREQUENCY     1600
#define HOMING_FREQ_HZ          4800
#define TIMER_CLK_FREQ          120000000UL



static inline uint32_t Freq_To_Period(uint32_t freq_hz)
{
    return (uint32_t)(TIMER_CLK_FREQ / (2UL * freq_hz) - 1UL);
}

typedef struct {
    gpt_instance_ctrl_t  *p_ctrl;
    const timer_cfg_t    *p_cfg;
    bsp_io_port_pin_t     en_pin;
    bsp_io_port_pin_t     dir_pin;
    uint32_t              freq_hz;
    volatile bool         running;
    volatile bool         homing;            /*复位标志位*/
    bool                  saved_direction;
    bool                  direction;            /* true = CW */
    float                 step_angle;
    uint16_t              micro_step;
    float                 screw_lead;								  /*丝杆导程*/
    float                 screw_total_length;				  /*丝杆总长*/
    uint32_t              spr;
    uint32_t              max_steps_limit;     /* 预计算整型软限位步数（避免 ISR 内浮点运算） */
    char                  name[4];
    volatile int64_t      pos_steps;
    bool                  limit_enabled;
    uint32_t              saved_freq_hz;

    /* 定长移动 */
    int64_t               target_pos_steps;
    volatile bool         move_active;

    /* S 形加减速 */
    volatile bool         accelerating;
    volatile bool         decelerating;
    volatile uint32_t     accel_count;
    volatile uint32_t     decel_count;
    uint32_t              accel_steps;         /* 动态加减速步数（短行程自适应截断防硬刹） */
    uint32_t              move_target_freq;
} motor_axis_t;

extern motor_axis_t g_axis_x;
extern motor_axis_t g_axis_y;
extern motor_axis_t g_axis_z;

void Motor_Axis_Init        (motor_axis_t *axis);
void Motor_Axis_Start       (motor_axis_t *axis);
void Motor_Axis_Stop        (motor_axis_t *axis);
void Motor_Axis_SetFreq     (motor_axis_t *axis, uint32_t freq_hz);
void Motor_Axis_SetDir      (motor_axis_t *axis, bool cw);
void Motor_Axis_ToggleDir   (motor_axis_t *axis);
void Motor_Axis_Enable      (motor_axis_t *axis);
void Motor_Axis_Disable     (motor_axis_t *axis);
void Motor_Axis_ResetPos    (motor_axis_t *axis);
bool Motor_Axis_IsAtLimit   (motor_axis_t *axis);
bool Motor_Axis_MoveRel     (motor_axis_t *axis, int32_t steps, uint32_t freq_hz);
bool Motor_Axis_MoveTo      (motor_axis_t *axis, int64_t pos,   uint32_t freq_hz);
bool Motor_Axis_MoveXY_Sync (int64_t target_x, int64_t target_y, uint32_t max_freq_hz);
int64_t Motor_Axis_GetPos   (const motor_axis_t *axis);

void calc_time(void);
void test_s_curve_x(void);

#endif