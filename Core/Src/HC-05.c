#include "HC-05.H"
#include "usart.h"
#include "stdio.h"
#include "string.h"
#include "lm2596s.h"
#include "tb6612.h"
#include "protocol.h"
#include "stdlib.h"
#include "oled.h"
#include "status.h"

extern int BASE_SPEED;
extern int TURN_GAIN;
extern int MAX_SPEED;
extern int MIN_SPEED;
extern uint8_t mode_1;
extern uint8_t oled_need_refresh;
extern uint16_t RPWM;
extern uint16_t LPWM;
extern char CMD[20];
extern char ACT[20];

uint8_t rx_instruction;
volatile uint8_t flag = 0;

char rx_buf[64];
volatile uint8_t rx_index = 0;

void send_msg(char *msg)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

void parse_cmd(char *cmd)
{
    char buf[128];
    // C - 切换运行/停止
    if(cmd[0] == 'C')
    {
        flag = !flag;
        Protocol_UpdateRunning(flag);
        if(!flag)
        {
        	memset(ACT, 0, sizeof(ACT));
        	strcpy(ACT, "STOP");
        }
        send_msg("OK\r\n");
    }
    // V - 参数设置
    else if(cmd[0] == 'V')
    {
    	if(strlen(cmd) < 4)
    	{
    		return;
    	}
    	if(cmd[2] != ':')
    	{
    		return;
    	}
    	int value = atoi(&cmd[3]);
        if(cmd[1] == '1')
        {
        	BASE_SPEED = value;
        	Protocol_UpdateParams(BASE_SPEED, TURN_GAIN, MAX_SPEED, MIN_SPEED);
            sprintf(buf, "BASE_SPEED = %d\r\n", BASE_SPEED);
            send_msg(buf);
        }
        else if(cmd[1] == '2')
        {
        	TURN_GAIN = value;
        	Protocol_UpdateParams(BASE_SPEED, TURN_GAIN, MAX_SPEED, MIN_SPEED);
            sprintf(buf, "TURN_GAIN = %d\r\n", TURN_GAIN);
            send_msg(buf);
        }
        else if(cmd[1] == '3')
        {
        	MAX_SPEED = value;
        	Protocol_UpdateParams(BASE_SPEED, TURN_GAIN, MAX_SPEED, MIN_SPEED);
            sprintf(buf, "MAX_SPEED = %d\r\n", MAX_SPEED);
            send_msg(buf);
        }
        else if(cmd[1] == '4')
        {
        	MIN_SPEED = value;
        	Protocol_UpdateParams(BASE_SPEED, TURN_GAIN, MAX_SPEED, MIN_SPEED);
            sprintf(buf, "MIN_SPEED = %d\r\n", MIN_SPEED);
            send_msg(buf);
        }
    }
    // Q - 查询状态
    else if(cmd[0] == 'Q')
    {
        if(cmd[1] == 'S')  // QS - 查询传感器
        {
            sprintf(buf, "S:%d,%d,%d,%d,%d\r\n",
                agv_state.sensors[0], agv_state.sensors[1],
                agv_state.sensors[2], agv_state.sensors[3],
                agv_state.sensors[4]);
            send_msg(buf);
        }
        else if(cmd[1] == 'P')  // QP - 查询参数
        {
            sprintf(buf, "P:%d,%d,%d,%d\r\n",
                BASE_SPEED, TURN_GAIN, MAX_SPEED, MIN_SPEED);
            send_msg(buf);
        }
        else if(cmd[1] == 'M')  // QM - 查询模式
        {
            sprintf(buf, "M:%d,%d\r\n", agv_state.control_mode, flag);
            send_msg(buf);
        }
        else  // Q - 查询全部(JSON)
        {
            Protocol_BuildStatusJSON(buf, sizeof(buf));
            send_msg(buf);
        }
    }
    // M - 设置控制模式
    else if(cmd[0] == 'M' && cmd[1] == ':')
    {
        int mode = atoi(&cmd[2]);
        if(mode == 0)
        {
            agv_state.control_mode = MODE_AUTO;
            memset(ACT, 0, sizeof(ACT));
            strcpy(ACT, "STOP");
            send_msg("MODE = auto\r\n");
        }
        else
        {
            agv_state.control_mode = MODE_MANUAL;
            NORMAL_SPEED(0, 0, 0, 0);
            LPWM = 0;
            RPWM = 0;
            memset(CMD, 0, sizeof(CMD));
            strcpy(CMD, "STOP");
            send_msg("MODE = manual\r\n");
        }
    }
    // F - 前进
    else if(cmd[0] == 'F' && cmd[1] == ':')
    {
        if(agv_state.control_mode == MODE_MANUAL)
        {
            int speed = atoi(&cmd[2]);
            Manual_Forward(speed);
            memset(CMD, 0, sizeof(CMD));
            strcpy(CMD, "FWD");
            LPWM = speed;
            RPWM = speed;
            send_msg("OK\r\n");
        }
        else
        {
            send_msg("ERR:manual mode required\r\n");
        }
    }
    // B - 后退
    else if(cmd[0] == 'B' && cmd[1] == ':')
    {
        if(agv_state.control_mode == MODE_MANUAL)
        {
            int speed = atoi(&cmd[2]);
            Manual_Backward(speed);
            memset(CMD, 0, sizeof(CMD));
            strcpy(CMD, "BACK");
            LPWM = speed;
            RPWM = speed;
            send_msg("OK\r\n");
        }
        else
        {
            send_msg("ERR:manual mode required\r\n");
        }
    }
    // R - 右转
    else if(cmd[0] == 'R' && cmd[1] == ':')
    {
        if(agv_state.control_mode == MODE_MANUAL)
        {
            // 格式 L:speed 或 L:speed,gain
            int speed = atoi(&cmd[2]);
            char *comma = strchr(&cmd[2], ',');
            int gain = comma ? atoi(comma + 1) : 100;
            Manual_TurnRight(speed, gain);
            memset(CMD, 0, sizeof(CMD));
            strcpy(CMD, "RIGHT");
            LPWM = speed + gain;
            RPWM = speed - gain;
            send_msg("OK\r\n");
        }
        else
        {
            send_msg("ERR:manual mode required\r\n");
        }
    }
    // L - 左转
    else if(cmd[0] == 'L' && cmd[1] == ':')
    {
        if(agv_state.control_mode == MODE_MANUAL)
        {
            int speed = atoi(&cmd[2]);
            char *comma = strchr(&cmd[2], ',');
            int gain = comma ? atoi(comma + 1) : 100;
            Manual_TurnLeft(speed, gain);
            memset(CMD, 0, sizeof(CMD));
            strcpy(CMD, "LEFT");
            LPWM = speed - gain;
            RPWM = speed + gain;
            send_msg("OK\r\n");
        }
        else
        {
            send_msg("ERR:manual mode required\r\n");
        }
    }
    // S - 停止
    else if(cmd[0] == 'S')
    {
        Manual_Stop();
        memset(CMD, 0, sizeof(CMD));
        strcpy(CMD, "STOP");
        LPWM = 0;
        RPWM = 0;
        send_msg("OK\r\n");
    }
    // D - 直接设置占空比
    else if(cmd[0] == 'D' && cmd[1] == ':')
    {
        if(agv_state.control_mode == MODE_MANUAL)
        {
            int d1=0, d2=0, d3=0, d4=0;
            sscanf(&cmd[2], "%d,%d,%d,%d", &d1, &d2, &d3, &d4);
            NORMAL_SPEED((uint16_t)d1, (uint16_t)d2, (uint16_t)d3, (uint16_t)d4);
            if(d4 > d1)
            {
                memset(CMD, 0, sizeof(CMD));
                strcpy(CMD, "RIGHT");
            }
            else if(d4 < d1)
            {
                memset(CMD, 0, sizeof(CMD));
                strcpy(CMD, "LEFT");
            }
            else if(d4 == d1)
			{
                memset(CMD, 0, sizeof(CMD));
                strcpy(CMD, "FWD");
			}
            LPWM = d4;
            RPWM = d1;
            send_msg("OK\r\n");
        }
        else
        {
            send_msg("ERR:manual mode required\r\n");
        }
    }
    // AR - 自动上报开关
    else if(cmd[0] == 'A' && cmd[1] == 'R' && cmd[2] == ':')
    {
        int en = atoi(&cmd[3]);
        agv_state.auto_report = (en != 0) ? 1 : 0;
        sprintf(buf, "AUTO_REPORT = %d\r\n", agv_state.auto_report);
        send_msg(buf);
    }
    // N - 切换OLED的屏幕页面
    else if(cmd[0] == 'N')
    {
    	mode_1 = !mode_1;
    	oled_need_refresh = 1;
        send_msg("OK\r\n");
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        if(rx_instruction == '\r')
        {
            // 忽略回车
        }
        else if(rx_instruction == '\n')
        {
            if(rx_index > 0)
            {
                rx_buf[rx_index] = '\0';
                parse_cmd(rx_buf);
            }
            rx_index = 0;
        }
        else
        {
            if(rx_index < sizeof(rx_buf) - 1)
            {
                rx_buf[rx_index++] = rx_instruction;
            }
            else
            {
                rx_index = 0;  // 缓冲区溢出，重置
            }
        }
        HAL_UART_Receive_IT(&huart1, &rx_instruction, 1);
    }
}
