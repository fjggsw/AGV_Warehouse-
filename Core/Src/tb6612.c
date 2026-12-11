#include "tb6612.h"
#include "tim.h"
#include "gpio.h"
#include "protocol.h"
#include "status.h"

#define STBY_Pin GPIO_PIN_3
#define STBY_GPIO_Port GPIOA

#define AIN1_right_front_Pin GPIO_PIN_0
#define AIN1_right_front_GPIO_Port GPIOA
#define AIN2_right_front_Pin GPIO_PIN_1
#define AIN2_right_front_GPIO_Port GPIOA
#define PWM_HTIM_2 htim2
#define PWM_CHANNEL_3 TIM_CHANNEL_3

#define AIN1_right_rear_Pin GPIO_PIN_4
#define AIN1_right_rear_GPIO_Port GPIOA
#define AIN2_right_rear_Pin GPIO_PIN_5
#define AIN2_right_rear_GPIO_Port GPIOA
#define PWM_HTIM_3 htim3
#define PWM_CHANNEL_1 TIM_CHANNEL_1

#define AIN1_left_front_Pin GPIO_PIN_7
#define AIN1_left_front_GPIO_Port GPIOA
#define AIN2_left_front_Pin GPIO_PIN_8
#define AIN2_left_front_GPIO_Port GPIOA
#define PWM_HTIM_1 htim1
#define PWM_CHANNEL_2 TIM_CHANNEL_2

#define AIN1_left_rear_Pin GPIO_PIN_10
#define AIN1_left_rear_GPIO_Port GPIOA
#define AIN2_left_rear_Pin GPIO_PIN_11
#define AIN2_left_rear_GPIO_Port GPIOA
#define PWM_HTIM_4 htim4
#define PWM_CHANNEL_2 TIM_CHANNEL_2

void TB6612_Init(void)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);

    HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&PWM_HTIM_2, PWM_CHANNEL_3);

    HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&PWM_HTIM_3, PWM_CHANNEL_1);

    HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&PWM_HTIM_1, PWM_CHANNEL_2);

    HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&PWM_HTIM_4, PWM_CHANNEL_2);
}

void NORMAL_SPEED(uint16_t duty1, uint16_t duty2, uint16_t duty3, uint16_t duty4)
{
    // 右前轮 - 正转
    HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, duty1);

    // 右后轮 - 反转
    HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, duty2);

    // 左前轮 - 反转
    HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, duty3);

    // 左后轮 - 正转
    HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, duty4);

    // 更新速度状态
    Protocol_UpdateSpeeds(duty1, duty2, duty3, duty4);
}
// 手动前进 - 所有轮子同向
void Manual_Forward(int speed)
{
if(speed < 0)
{
	speed = 0;
}
if(speed > 1000)
{
	speed = 1000;
}
// 右前轮 - 正转
HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, (uint16_t)speed);

// 右后轮 - 正转
HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, (uint16_t)speed);

// 左前轮 - 正转
HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, (uint16_t)speed);

// 左后轮 - 正转
HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, (uint16_t)speed);

Protocol_UpdateSpeeds(speed, speed, speed, speed);
}

// 手动后退
void Manual_Backward(int speed)
{
if(speed < 0) speed = 0;
if(speed > 1000) speed = 1000;

// 右前轮 - 反转
HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, (uint16_t)speed);

// 右后轮 - 反转
HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, (uint16_t)speed);

// 左前轮 - 反转
HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, (uint16_t)speed);

// 左后轮 - 反转
HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, (uint16_t)speed);

Protocol_UpdateSpeeds(speed, speed, speed, speed);
}

// 手动左转 - 差速转向
void Manual_TurnLeft(int speed, int gain)
{
if(speed < 0)
{
	speed = 0;
}
if(speed > 999)
{
	speed = 999;
}
if(gain < 0)
{
	gain = 0;
}
if(gain > speed)
{
	gain = speed;
}

int left_speed = speed - gain;
int right_speed = speed + gain;
if(left_speed < 0)
{
	left_speed = 0;
}
if(right_speed > 1000)
{
	right_speed = 1000;
}

// 右侧轮子速度快
HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, (uint16_t)right_speed);

HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, (uint16_t)right_speed);

// 左侧轮子速度慢
HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, (uint16_t)left_speed);

HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, (uint16_t)left_speed);

Protocol_UpdateSpeeds(right_speed, right_speed, left_speed, left_speed);
}

// 手动右转 - 差速转向
void Manual_TurnRight(int speed, int gain)
{
if(speed < 0)
{
	speed = 0;
}
if(speed > 1000)
{
	speed = 1000;
}
if(gain < 0)
{
	gain = 0;
}
if(gain > speed)
{
	gain = speed;
}
int left_speed = speed + gain;
int right_speed = speed - gain;
if(right_speed < 0)
{
	right_speed = 0;
}
if(left_speed > 1000)
{
	left_speed = 1000;
}

// 右侧轮子速度慢
HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, (uint16_t)right_speed);

HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, (uint16_t)right_speed);

// 左侧轮子速度快
HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_SET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, (uint16_t)left_speed);

HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
__HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, (uint16_t)left_speed);

Protocol_UpdateSpeeds(right_speed, right_speed, left_speed, left_speed);
}

// 手动停止
void Manual_Stop(void)
{
NORMAL_SPEED(0, 0, 0, 0);
}

void NORMAL_l3g4200d_SPEED(int16_t duty1, int16_t duty2, int16_t duty3, int16_t duty4)
{
	int16_t raw1 = duty1;
	int16_t raw2 = duty2;
	int16_t raw3 = duty3;
	int16_t raw4 = duty4;
	if(duty1 >= 0)
	{
        HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_RESET);
	}
	else
	{
        HAL_GPIO_WritePin(AIN1_right_front_GPIO_Port, AIN1_right_front_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_right_front_GPIO_Port, AIN2_right_front_Pin, GPIO_PIN_SET);
        duty1 = -duty1;
	}
	__HAL_TIM_SET_COMPARE(&PWM_HTIM_2, PWM_CHANNEL_3, duty1);

	if(duty2 >= 0)
	{
        HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_SET);
	}
	else
	{
        HAL_GPIO_WritePin(AIN1_right_rear_GPIO_Port, AIN1_right_rear_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_right_rear_GPIO_Port, AIN2_right_rear_Pin, GPIO_PIN_RESET);
        duty2 = -duty2;
	}
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_3, PWM_CHANNEL_1, duty2);

    if(duty3 >= 0)
    {
        HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_left_front_GPIO_Port, AIN1_left_front_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_left_front_GPIO_Port, AIN2_left_front_Pin, GPIO_PIN_RESET);
        duty3 = -duty3;
    }
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_1, PWM_CHANNEL_2, duty3);

    if(duty4 >= 0)
    {
        HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_left_rear_GPIO_Port, AIN1_left_rear_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_left_rear_GPIO_Port, AIN2_left_rear_Pin, GPIO_PIN_SET);
        duty4 = -duty4;
    }
    __HAL_TIM_SET_COMPARE(&PWM_HTIM_4, PWM_CHANNEL_2, duty4);

    // 更新速度状态
    Protocol_UpdateSpeeds(raw1, raw2, raw3, raw4);
}
