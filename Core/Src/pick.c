#include "pick.h"
#include "tim.h"
#include "stdint.h"

#define CLAMP_OPEN_ANGLE    0
#define CLAMP_CLOSE_ANGLE   45

void Servo_SetAngle(int angle)
{
	uint16_t pwm_val;
	if(angle > 180)
	{
		angle = 180;
	}
	pwm_val = 500 + (angle * 2000 / 180);
	__HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, pwm_val);
}

void Clamp_Close(void)
{
	Servo_SetAngle(CLAMP_CLOSE_ANGLE);
}

void Clamp_Open(void)
{
	Servo_SetAngle(CLAMP_OPEN_ANGLE);
}
