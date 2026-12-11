#include "hc_sr04.h"
#include "tim.h"
#include "gpio.h"
#include "math.h"

#define TRIG_PORT GPIOB
#define TRIG_PIN  GPIO_PIN_7

extern TIM_HandleTypeDef htim5;

static volatile uint32_t IC_Val1 = 0;
static volatile uint32_t IC_Val2 = 0;
static volatile uint8_t Is_First_Captured = 0;
static volatile uint32_t Distance = 0;
static volatile uint8_t Measure_Ready = 0;
static volatile uint8_t Measure_Busy = 0;

void HCSR04_Init(void)
{
	Is_First_Captured = 0;
	Distance = 0;
	Measure_Ready = 0;
	Measure_Busy = 0;
	HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_2);
}

static void HCSR04_Trigger(void)
{
	HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
	for (volatile int i = 0; i < 200; i++);
	HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
	for (volatile int i = 0; i < 2000; i++);
	HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
}

void HCSR04_StartMeasure(void)
{
	if (Measure_Busy)
	{
		return;
	}
	Measure_Busy = 1;
	Measure_Ready = 0;
	Is_First_Captured = 0;
	Distance = 0;
	HCSR04_Trigger();
}
uint8_t HCSR04_IsReady(void)
{
	return Measure_Ready;
}

float HCSR04_GetDistance(void)
{
	static float last_valid_dist = 0;
	if (!Measure_Ready)
	{
		return -1;
	}
	Measure_Ready = 0;
	Measure_Busy = 0;
	if (Distance < 100 || Distance > 10000)
	{
		return -1;
	}
	float dist = Distance * 0.034f / 2.0f;
	if(last_valid_dist > 0 && fabsf(dist - last_valid_dist >= 30))
	{
		return last_valid_dist;
	}
	return dist;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM5 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
	{
		if (Is_First_Captured == 0)
		{
			IC_Val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
			Is_First_Captured = 1;
			__HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_FALLING);
		}
		else
		{
			IC_Val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
			if (IC_Val2 > IC_Val1)
			{
				Distance = IC_Val2 - IC_Val1;
			}
			else
			{
				Distance = (0xFFFF - IC_Val1) + IC_Val2;
			}
			Is_First_Captured = 0;
			Measure_Ready = 1;
			__HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_RISING);
		}
	}
}
