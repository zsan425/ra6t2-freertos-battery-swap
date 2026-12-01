#include "bsp_servo.h"

#define SERVO_PWM_CTRL   &g_servo_pwm_ctrl
#define SERVO_PWM_CFG    &g_servo_pwm_cfg

static void Servo_SetAngle(uint8_t degree)
{
    timer_info_t info;
    uint32_t period_counts;
    uint32_t duty;

    R_GPT_InfoGet(SERVO_PWM_CTRL, &info);
    period_counts = info.period_counts;

    /* 角度占空比计算 */
    duty = (uint32_t)((0.5f + (float)degree / 180.0f * 2.0f) / 20.0f * (float)period_counts);

    R_GPT_DutyCycleSet(SERVO_PWM_CTRL, period_counts - duty, GPT_IO_PIN_GTIOCA);
}

void Servo_Init(void)
{
    fsp_err_t err;

    err = R_GPT_Open(SERVO_PWM_CTRL, SERVO_PWM_CFG);
    assert(FSP_SUCCESS == err);

    err = R_GPT_Start(SERVO_PWM_CTRL);
    assert(FSP_SUCCESS == err);

    /* 初始默认松开*/
    Servo_Release();
}

void Servo_Grip(void)
{
    Servo_SetAngle(SERVO_GRIP_DEG);
}

void Servo_Release(void)
{
    Servo_SetAngle(SERVO_RELEASE_DEG);
}