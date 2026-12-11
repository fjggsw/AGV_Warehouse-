#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include "main.h"

// 控制模式枚举
typedef enum {
    MODE_AUTO = 0,      // 自动循迹模式
    MODE_MANUAL = 1     // 手动控制模式
} ControlMode;

// 循迹状态枚举
typedef enum {
    FOLLOW_MODE = 0,
    HOLD_MODE = 1,
    SEARCH_MODE = 2,
	TURN_MODE = 3,
    STOP_MODE = 4
} FollowMode;

// AGV 状态结构体
typedef struct {
    // 参数
    int16_t base_speed;
    int16_t turn_gain;
    int16_t max_speed;
    int16_t min_speed;

    // 传感器
    uint8_t sensors[5];

    // 状态
    ControlMode control_mode;
    uint8_t running;        // flag 状态
    FollowMode follow_mode;

    // 速度
    uint16_t speeds[4];     // 右前、右后、左前、左后

    // 误差
    int16_t error;

    // 自动上报
    uint8_t auto_report;
} AGVState;

extern AGVState agv_state;

// 初始化
void Protocol_Init(void);

// 构建JSON状态响应
uint16_t Protocol_BuildStatusJSON(char *buf, uint16_t buf_size);

// 更新传感器状态
void Protocol_UpdateSensors(uint8_t s1, uint8_t s2, uint8_t s3, uint8_t s4, uint8_t s5);

// 更新速度状态
void Protocol_UpdateSpeeds(uint16_t s1, uint16_t s2, uint16_t s3, uint16_t s4);

// 更新误差
void Protocol_UpdateError(int16_t err);

// 更新模式
void Protocol_UpdateFollowMode(FollowMode mode);

// 更新运行状态
void Protocol_UpdateRunning(uint8_t running);

// 更新参数
void Protocol_UpdateParams(int16_t base, int16_t gain, int16_t max, int16_t min);

#endif
