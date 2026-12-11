#ifndef __OLED_H
#define __OLED_H

#include "stm32g4xx_hal.h"

void OLED_WriteCommand(uint8_t cmd);
void OLED_WriteData(uint8_t dataByte);
void OLED_SetCursor(uint8_t page, uint8_t column);
void OLED_Clear(void);
void OLED_Init(void);
void OLED_ShowChar(uint8_t page, uint8_t col, char chr);
void OLED_ShowString(uint8_t page, uint8_t col, char *str);
void OLED_ShowAutoPage(void);
void OLED_ShowManualPage(void);
void OLED_Work(void);

#endif
