#include "status.h"
#include "stdint.h"
#include "gpio.h"
#include "hc_sr04.h"

char TASK[10] = "A -> B";
float DIST = 0;
char ACT[20] = "STOP";
char IR[10];
char CMD[20] = "STOP";
uint16_t LPWM;
uint16_t RPWM;
float V = 1.0;
