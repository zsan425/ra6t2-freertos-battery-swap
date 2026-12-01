#ifndef __BSP_SERVO_H__
#define __BSP_SERVO_H__

#include "hal_data.h"
#include <stdint.h>

#include <stdbool.h>

#define SERVO_GRIP_DEG   135   /* 抓取 */
#define SERVO_RELEASE_DEG  45 /*  松开*/

void Servo_InitWithState(bool initial_grip);
void Servo_Init(void);
void Servo_Grip(void);
void Servo_Release(void);

#endif