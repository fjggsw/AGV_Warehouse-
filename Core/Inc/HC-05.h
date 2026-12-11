#ifndef __HC05_H
#define __HC05_H

#include "main.h"

void parse_cmd(char *cmd);
void send_msg(char *msg);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

extern volatile uint8_t flag;

#endif
