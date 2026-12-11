#include "stdint.h"
#include "lm2596s.h"
#include "tim.h"
#include "gpio.h"
#include "tb6612.h"
#include "key.h"
#include "protocol.h"
#include "status.h"
#include "string.h"
#include "l3g4200d.h"
#include "math.h"
#include "pick.h"

#define OUT1 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)
#define OUT2 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1)
#define OUT3 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2)
#define OUT4 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3)
#define OUT5 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4)

#define pick_left  HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1)
#define pick_right HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2)

int BASE_SPEED = 500;
int TURN_GAIN = 50;
int MAX_SPEED = 900;
int MIN_SPEED = 50;

#define FOLLOW  0
#define HOLD    1
#define SEARCH  2
#define TURN    3
#define RECOVER 4
#define STOP    5

static uint8_t mode = FOLLOW;
static int last_error = 0;
static uint32_t lost_time = 0;
static int search_level = 0;
static uint32_t search_time = 0;
static uint16_t last_left = 0;
static uint16_t last_right = 0;
static uint8_t init = 0;
static uint32_t recover_start = 0;
static uint32_t recover_ok_time = 0;
static uint8_t pick_avoid = 0;
static uint8_t avoiding = 0;

extern uint8_t state;
extern uint8_t flag;
extern float angle;
extern char ACT[20];
extern float DIST;

static int limit(int v)
{
	if (v > MAX_SPEED)
	{
		return MAX_SPEED;
	}
	if (v < MIN_SPEED)
	{
		return MIN_SPEED;
	}
	return v;
}

static int get_error(void)
{
	int sum = 0;
	int count = 0;
	uint8_t s1 = 0;
	uint8_t s2 = 0;
	uint8_t s3 = 0;
	uint8_t s4 = 0;
	uint8_t s5 = 0;
	if (OUT1 == GPIO_PIN_RESET)
	{
		s1 = 1;
		sum += -4; count++;
	}
	if (OUT2 == GPIO_PIN_RESET)
	{
		s2 = 1;
		sum += -2; count++;
	}
	if (OUT3 == GPIO_PIN_RESET)
	{
		s3 = 1;
		sum += 0; count++;
	}
	if (OUT4 == GPIO_PIN_RESET)
	{
		s4 = 1;
		sum += 2; count++;
	}
	if (OUT5 == GPIO_PIN_RESET)
	{
		s5 = 1;
		sum += 4; count++;
	}
	Protocol_UpdateSensors(s1, s2, s3, s4, s5);
	if (count == 0)
	{
		return 999;
	}
	return sum / count;
}

void speed_control(void)
{
	if (agv_state.control_mode == MODE_MANUAL)
	{
		return;
	}
	static uint8_t picking = 0;
	static uint32_t pick_timer = 0;
	static uint8_t pick_step = 0;
	static uint32_t pick_avoid_time = 0;
	if (pick_right == GPIO_PIN_RESET && flag && agv_state.control_mode == MODE_AUTO && picking == 0 && avoiding == 0)
	{
		picking = 1;
		pick_step = 0;
		pick_timer = HAL_GetTick();
		NORMAL_SPEED(0, 0, 0, 0);
		return;
	}
	if (pick_left == GPIO_PIN_RESET && flag && agv_state.control_mode == MODE_AUTO && picking == 0 && avoiding == 0 && (HAL_GetTick() - pick_avoid_time > 10000))
	{
		picking = 1;
		pick_step = 0;
		pick_timer = HAL_GetTick();
		NORMAL_SPEED(0, 0, 0, 0);
		return;
	}
	if (picking)
	{
		switch (pick_step)
		{
		case 0:
			NORMAL_SPEED(0, 0, 0, 0);
			if (HAL_GetTick() - pick_timer > 100)
			{
				pick_timer = HAL_GetTick();
				if(pick_right == GPIO_PIN_RESET)
				{
					pick_step = 1;
					pick_timer = HAL_GetTick();
				}
				else if(pick_left == GPIO_PIN_RESET)
				{
					pick_step = 2;
					pick_timer = HAL_GetTick();
				}
				else
				{
					pick_step = 0;
					picking = 0;
				}
			}
			return;
		case 1:
			Clamp_Close();
			pick_step = 3;
			pick_timer = HAL_GetTick();
			return;
		case 2:
			Clamp_Open();
			pick_step = 4;
			pick_timer = HAL_GetTick();
			return;
		case 3:
			NORMAL_SPEED(500, 500, 500, 500);
			if (HAL_GetTick() - pick_timer > 500)
			{
				pick_step = 0;
				picking = 0;
			}
			return;
		case 4:
			NORMAL_SPEED(0, 0, 0, 0);
			return;
		}
		return;
	}
	static uint8_t avoid_step = 0;
	static uint32_t avoid_step_time = 0;
	static uint32_t first_fwd_time = 0;
	static uint32_t second_fwd_time = 0;
	static int avoid_get_error = 0;
	if ((DIST < 15 && DIST >2 && flag && agv_state.control_mode == MODE_AUTO && avoiding == 0) || (pick_avoid == 1))
	{
		avoiding = 1;
		pick_avoid = 0;
		NORMAL_l3g4200d_SPEED(0,0,0,0);
		l3g4200d_Calibrate();
		angle = 0;
		avoid_step = 0;
		avoid_step_time = HAL_GetTick();
		return;
	}
	if (avoiding)
	{
		switch (avoid_step)
		{
		case 0:
			if(HAL_GetTick() - avoid_step_time < 500)
			{
				NORMAL_l3g4200d_SPEED(-600, -600, -600, -600);
				memset(ACT, 0, sizeof(ACT));
				strcpy(ACT,"BACK");
				return;
			}
			avoid_step_time = 0;
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			angle = 0;
			avoid_step = 1;
			return;
		case 1:
			if(fabs(angle) < 60)
			{
				NORMAL_l3g4200d_SPEED(900, 900, -900, -900);
				return;
			}
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			angle = 0;
			avoid_step = 2;
			first_fwd_time = HAL_GetTick();
			return;
		case 2:
			if(HAL_GetTick() - first_fwd_time < 2000)
			{
				NORMAL_l3g4200d_SPEED(500, 500, 500, 500);
				return;
			}
			first_fwd_time = 0;
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			angle = 0;
			l3g4200d_Calibrate();
			avoid_step = 3;
			return;
		case 3:
			if(fabs(angle) < 90)
			{
				NORMAL_l3g4200d_SPEED(-900, -900, 900, 900);
				return;
			}
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			angle = 0;
			avoid_step = 4;
			second_fwd_time = HAL_GetTick();
			pick_avoid_time = HAL_GetTick();
			return;
		case 4:
			NORMAL_l3g4200d_SPEED(500, 500, 500, 500);
			avoid_get_error = get_error();
			if(avoid_get_error != 999)
			{
				avoiding = 0;
				mode = FOLLOW;
				avoid_step = 0;
				angle = 0;
				init = 0;
				return;
			}
			if(HAL_GetTick() - second_fwd_time > 5000)
			{
				avoiding = 0;
				mode = STOP;
				avoid_step = 0;
				second_fwd_time = 0;
				return;
			}
			if(avoid_get_error == 999)
			{
				return;
			}
		}
		return;
	}
	if (flag == 0)
	{
		NORMAL_SPEED(0, 0, 0, 0);
		last_error = 0;
		lost_time = 0;
		search_level = 0;
		search_time = 0;
		last_left = 0;
		last_right = 0;
		Protocol_UpdateFollowMode(FOLLOW_MODE);
		memset(ACT, 0, sizeof(ACT));
		strcpy(ACT, "STOP");
		return;
	}
	int error = get_error();
	Protocol_UpdateError(error);
	if (error != 999)
	{
		mode = FOLLOW;
	}
	else
	{
		if (mode == FOLLOW)
		{
			mode = HOLD;
			lost_time = HAL_GetTick();
		}
	}
	switch (mode)
	{
	case FOLLOW:
	{
		lost_time = 0;
		search_level = 0;
		int abs_err = error > 0 ? error : -error;
		last_error = error;
		int gain = TURN_GAIN + abs_err * 25;
		if (gain > 150)
		{
			gain = 150;
		}
		int left = BASE_SPEED + error * gain;
		int right = BASE_SPEED - error * gain;
		left = limit(left);
		right = limit(right);
		if (left > right)
		{
			memset(ACT, 0, sizeof(ACT));
			strcpy(ACT, "RIGHT");
		}
		if (right > left)
		{
			memset(ACT, 0, sizeof(ACT));
			strcpy(ACT, "LEFT");
		}
		if (right == left)
		{
			memset(ACT, 0, sizeof(ACT));
			strcpy(ACT, "FWD");
		}
		NORMAL_SPEED(left, left, right, right);
		last_left = left;
		last_right = right;
		Protocol_UpdateFollowMode(FOLLOW_MODE);
		return;
	}
	case HOLD:
	{
		if (HAL_GetTick() - lost_time < 50)
		{
			NORMAL_SPEED(last_left, last_left, last_right, last_right);
			if (last_left > last_right)
			{
				memset(ACT, 0, sizeof(ACT));
				strcpy(ACT, "RIGHT");
			}
			if (last_right > last_left)
			{
				memset(ACT, 0, sizeof(ACT));
				strcpy(ACT, "LEFT");
			}
			if (last_right == last_left)
			{
				memset(ACT, 0, sizeof(ACT));
				strcpy(ACT, "FWD");
			}
			Protocol_UpdateFollowMode(HOLD_MODE);
			return;
		}
		mode = SEARCH;
		search_level = 0;
		search_time = HAL_GetTick();
		return;
	}
	case SEARCH:
	{
		uint16_t final_left_speed;
		uint16_t final_right_speed;
		uint32_t t = HAL_GetTick() - search_time;
		search_level = t / 110;
		int offset = 100 + search_level * 40;
		if (offset > 400)
		{
			offset = 400;
		}
		if (last_error < 0)
		{
			final_left_speed = limit(last_left - offset);
			final_right_speed = limit(last_right + offset);
			memset(ACT, 0, sizeof(ACT));
			strcpy(ACT, "LEFT");
			NORMAL_SPEED(final_left_speed, final_left_speed, final_right_speed, final_right_speed);
		}
		else
		{
			final_left_speed = limit(last_left + offset);
			final_right_speed = limit(last_right - offset);
			memset(ACT, 0, sizeof(ACT));
			strcpy(ACT, "RIGHT");
			NORMAL_SPEED(final_left_speed, final_left_speed, final_right_speed, final_right_speed);
		}
		Protocol_UpdateFollowMode(SEARCH_MODE);
		if (t > 800)
		{
			mode = TURN;
			angle = 0;
		}
		return;
	}
	case TURN:
	{
		memset(ACT, 0, sizeof(ACT));
		strcpy(ACT, "TURN");
		uint8_t line_ok = 0;
		if (OUT2 == GPIO_PIN_RESET || OUT3 == GPIO_PIN_RESET || OUT4 == GPIO_PIN_RESET || OUT1 == GPIO_PIN_RESET || OUT5 == GPIO_PIN_RESET)
		{
			line_ok = 1;
		}
		int dir = (last_error < 0) ? -1 : 1;
		static uint32_t turn_start = 0;
		if (init == 0)
		{
			angle = 0;
			l3g4200d_Calibrate();
			turn_start = HAL_GetTick();
			init = 1;
		}
		l3g4200d_Update();
		float a = fabs(angle);
		if (line_ok)
		{
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			mode = RECOVER;
			recover_start = HAL_GetTick();
			recover_ok_time = 0;
			init = 0;
			return;
		}
		if(a < 60)
		{
			NORMAL_l3g4200d_SPEED(600 * dir, 600 * dir, -600 * dir, -600 * dir);
		}
		else
		{
			NORMAL_l3g4200d_SPEED(0, 0, 0, 0);
			mode = STOP;
			recover_start = HAL_GetTick();
			recover_ok_time = 0;
			init = 0;
			return;
		}
		if (HAL_GetTick() - turn_start > 3000)
		{
			mode = STOP;
			init = 0;
			return;
		}
		Protocol_UpdateFollowMode(TURN_MODE);
		return;
	}
	case RECOVER:
	{
		memset(ACT, 0, sizeof(ACT));
		strcpy(ACT, "RECOVER");
		if (OUT3 == GPIO_PIN_RESET)
		{
			NORMAL_SPEED(500, 500, 500, 500);
		}
		else if(OUT2 == GPIO_PIN_RESET || OUT1 == GPIO_PIN_RESET)
		{
			NORMAL_SPEED(550, 550, 450, 450);
		}
		else if(OUT4 == GPIO_PIN_RESET || OUT5 == GPIO_PIN_RESET)
		{
			NORMAL_SPEED(450, 450, 550, 550);
		}
		uint8_t center_ok = 0;
		if (OUT3 == GPIO_PIN_RESET || OUT2 == GPIO_PIN_RESET || OUT4 == GPIO_PIN_RESET || OUT1 == GPIO_PIN_RESET || OUT5 == GPIO_PIN_RESET)
		{
			center_ok = 1;
		}
		if (center_ok)
		{
			if (recover_ok_time == 0)
			{
				recover_ok_time = HAL_GetTick();
			}
			if (HAL_GetTick() - recover_ok_time > 50)
			{
				mode = FOLLOW;
				recover_ok_time = 0;
				return;
			}
		}
		else
		{
			recover_ok_time = 0;
		}
		if (HAL_GetTick() - recover_start > 100)
		{
			mode = SEARCH;
			recover_ok_time = 0;
			return;
		}
		Protocol_UpdateFollowMode(FOLLOW_MODE);
		return;
	}
	case STOP:
	{
		NORMAL_SPEED(0, 0, 0, 0);
		memset(ACT, 0, sizeof(ACT));
		strcpy(ACT, "STOP");
		Protocol_UpdateFollowMode(STOP_MODE);
		return;
	}
	return;
	}
}
