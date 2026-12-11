#ifndef __TB6612_H
#define __TB6612_H

#include "main.h"

void TB6612_Init(void);
void NORMAL_SPEED(uint16_t duty1, uint16_t duty2, uint16_t duty3, uint16_t duty4);
// 手动控制函数
void Manual_Forward(int speed);
void Manual_Backward(int speed);
void Manual_TurnLeft(int speed, int gain);
void Manual_TurnRight(int speed, int gain);
void Manual_Stop(void);
void NORMAL_l3g4200d_SPEED(int16_t duty1, int16_t duty2, int16_t duty3, int16_t duty4);

#endif
