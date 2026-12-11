#include "protocol.h"
#include "stdio.h"
#include "string.h"
#include "status.h"

AGVState agv_state;

void Protocol_Init(void)
{
    agv_state.base_speed = 400;
    agv_state.turn_gain = 50;
    agv_state.max_speed = 900;
    agv_state.min_speed = 50;
    agv_state.control_mode = MODE_AUTO;
    agv_state.running = 0;
    agv_state.follow_mode = FOLLOW_MODE;
    agv_state.error = 0;
    agv_state.auto_report = 0;
    memset(agv_state.sensors, 0, sizeof(agv_state.sensors));
    memset(agv_state.speeds, 0, sizeof(agv_state.speeds));
}

void Protocol_UpdateSensors(uint8_t s1, uint8_t s2, uint8_t s3, uint8_t s4, uint8_t s5)
{
    agv_state.sensors[0] = s1;
    agv_state.sensors[1] = s2;
    agv_state.sensors[2] = s3;
    agv_state.sensors[3] = s4;
    agv_state.sensors[4] = s5;
}

void Protocol_UpdateSpeeds(uint16_t s1, uint16_t s2, uint16_t s3, uint16_t s4)
{
    agv_state.speeds[0] = s1;
    agv_state.speeds[1] = s2;
    agv_state.speeds[2] = s3;
    agv_state.speeds[3] = s4;
}

void Protocol_UpdateError(int16_t err)
{
    agv_state.error = err;
}

void Protocol_UpdateFollowMode(FollowMode mode)
{
    agv_state.follow_mode = mode;
}

void Protocol_UpdateRunning(uint8_t running)
{
    agv_state.running = running;
}

void Protocol_UpdateParams(int16_t base, int16_t gain, int16_t max, int16_t min)
{
    agv_state.base_speed = base;
    agv_state.turn_gain = gain;
    agv_state.max_speed = max;
    agv_state.min_speed = min;
}

uint16_t Protocol_BuildStatusJSON(char *buf, uint16_t buf_size)
{
    static const char *follow_mode_str[] = {"follow", "hold", "search", "stop"};
    static const char *control_mode_str[] = {"auto", "manual"};

    int len = snprintf(buf, buf_size,"{\"type\":\"status\","
            "\"params\":{\"base\":%d,"
            "\"gain\":%d,\"max\":%d,"
            "\"min\":%d},"
            "\"sensors\":[%d,%d,%d,%d,%d],"
            "\"mode\":\"%s\","
            "\"follow\":\"%s\","
            "\"flag\":%d,"
            "\"speeds\":[%d,%d,%d,%d],"
            "\"error\":%d}\r\n",
        agv_state.base_speed,
        agv_state.turn_gain,
        agv_state.max_speed,
        agv_state.min_speed,
        agv_state.sensors[0],
        agv_state.sensors[1],
        agv_state.sensors[2],
        agv_state.sensors[3],
        agv_state.sensors[4],
        control_mode_str[agv_state.control_mode],
        follow_mode_str[agv_state.follow_mode],
        agv_state.running,
        agv_state.speeds[0],
        agv_state.speeds[1],
        agv_state.speeds[2],
        agv_state.speeds[3],
        agv_state.error
    );

    if (len < 0) len = 0;
    if ((uint16_t)len >= buf_size) len = buf_size - 1;
    return (uint16_t)len;
}
