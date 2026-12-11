#ifndef __HC_SR04_H
#define __HC_SR04_H

#include "main.h"

void HCSR04_Init(void);
void HCSR04_StartMeasure(void);
uint8_t HCSR04_IsReady(void);
float HCSR04_GetDistance(void);

#endif
