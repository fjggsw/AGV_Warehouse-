#include "oled.h"
#include "stdio.h"
#include "string.h"
#include "oledfont.h"
#include "status.h"
#include "protocol.h"
#include "hc_sr04.h"
#include "lm2596s.h"

extern I2C_HandleTypeDef hi2c3;

uint8_t mode_1 = 0;
uint8_t oled_need_refresh = 1;

extern char TASK[20];
extern float DIST;
extern char ACT[20];
extern char IR[10];
extern char CMD[20];
extern uint16_t LPWM;
extern uint16_t RPWM;
extern float V;

void OLED_WriteCommand(uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};
    HAL_I2C_Master_Transmit(&hi2c3, 0x3C << 1, data, 2, HAL_MAX_DELAY);
}

void OLED_WriteData(uint8_t dataByte)
{
    uint8_t data[2] = {0x40, dataByte};
    HAL_I2C_Master_Transmit(&hi2c3, 0x3C << 1, data, 2, HAL_MAX_DELAY);
}

void OLED_SetCursor(uint8_t page, uint8_t column)
{
    column += 2;
    OLED_WriteCommand(0xB0 + page);
    OLED_WriteCommand(0x10 | ((column & 0xF0) >> 4));
    OLED_WriteCommand(0x00 | (column & 0x0F));
}

void OLED_Clear(void)
{
    for(uint8_t i = 0; i < 8; i++)
    {
        OLED_SetCursor(i, 0);
        for(uint8_t j = 0; j < 128; j++)
            OLED_WriteData(0x00);
    }
}

void OLED_Init(void)
{
    OLED_WriteCommand(0xAE);
    OLED_WriteCommand(0xD5);
    OLED_WriteCommand(0x80);
    OLED_WriteCommand(0xA8);
    OLED_WriteCommand(0x3F);
    OLED_WriteCommand(0xD3);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(0x40);
    OLED_WriteCommand(0x8D);
    OLED_WriteCommand(0x14);
    OLED_WriteCommand(0xA1);
    OLED_WriteCommand(0xC8);
    OLED_WriteCommand(0xDA);
    OLED_WriteCommand(0x12);
    OLED_WriteCommand(0x81);
    OLED_WriteCommand(0x7F);
    OLED_WriteCommand(0xD9);
    OLED_WriteCommand(0xF1);
    OLED_WriteCommand(0xDB);
    OLED_WriteCommand(0x20);
    OLED_WriteCommand(0xA4);
    OLED_WriteCommand(0xA6);
    OLED_WriteCommand(0xAF);
}

void OLED_ShowChar(uint8_t page, uint8_t col, char chr)
{
    chr -= ' ';
    OLED_SetCursor(page, col);

    for(int i = 0; i < 6; i++)
        OLED_WriteData(OLED_F6x8[(uint8_t)chr][i]);
}

void OLED_ShowString(uint8_t page, uint8_t col, char *str)
{
    while(*str)
    {
        OLED_ShowChar(page, col, *str);
        col += 6;

        if(col > 122)
        {
            col = 0;
            page++;
        }
        str++;
    }
}

static void OLED_ReadIR(void)
{
    IR[0] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)==GPIO_PIN_RESET)?'0':'1';
    IR[1] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1)==GPIO_PIN_RESET)?'0':'1';
    IR[2] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2)==GPIO_PIN_RESET)?'0':'1';
    IR[3] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3)==GPIO_PIN_RESET)?'0':'1';
    IR[4] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4)==GPIO_PIN_RESET)?'0':'1';
    IR[5] = '\0';
}

void OLED_ShowAutoPage(void)
{
    char buf[32];
    OLED_ShowString(0,0,"AUTO");
    uint8_t bt = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    sprintf(buf, "BT:%d", bt);
    OLED_ShowString(0, 66, buf);
    sprintf(buf,"V:%.2f",V);
    OLED_ShowString(1,0,buf);
    sprintf(buf,"DIST:%.2f",DIST);
    OLED_ShowString(3,0,buf);
    sprintf(buf,"ACT:%-10s",ACT);
    OLED_ShowString(4,0,buf);
    OLED_ReadIR();
    sprintf(buf,"IR:%s",IR);
    OLED_ShowString(6,0,buf);
    uint32_t t = HAL_GetTick() / 1000;
    uint32_t min = t / 60;
    uint32_t sec = t % 60;
    sprintf(buf, "UP:%02lu:%02lu", min, sec);
    OLED_ShowString(7, 0, buf);

}

void OLED_ShowManualPage(void)
{
    char buf[32];
    OLED_ShowString(0,0,"MANUAL");
    uint8_t bt = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    sprintf(buf, "BT:%d", bt);
    OLED_ShowString(0, 66, buf);
    sprintf(buf,"CMD:%-10s",CMD);
    OLED_ShowString(1,0,buf);
    sprintf(buf,"LPWM:%-10d",LPWM);
    OLED_ShowString(3,0,buf);
    sprintf(buf,"RPWM:%-10d",RPWM);
    OLED_ShowString(4,0,buf);
    OLED_ReadIR();
    sprintf(buf,"IR:%s",IR);
    OLED_ShowString(6,0,buf);
    uint32_t t = HAL_GetTick() / 1000;
    uint32_t min = t / 60;
    uint32_t sec = t % 60;
    sprintf(buf, "UP:%02lu:%02lu", min, sec);
    OLED_ShowString(7, 0, buf);
}

void OLED_Work(void)
{
    static uint8_t last_mode = 255;
    if(last_mode != mode_1)
    {
        OLED_Clear();
        last_mode = mode_1;
    }
    if(mode_1 == 0)
        OLED_ShowAutoPage();
    else
        OLED_ShowManualPage();
}
