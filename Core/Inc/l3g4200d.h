#ifndef __l3g4200d_H
#define __l3g4200d_H

#include "main.h"

void l3g4200d_Init(void);
int16_t l3g4200d_GetGyroZ(void);
void l3g4200d_Calibrate();
void l3g4200d_Update();
void l34200d_zero();

#endif
