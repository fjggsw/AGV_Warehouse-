#include "l3g4200d.h"
#include "i2c.h"
#include "status.h"

float gyro_offset = 0;
float angle = 0;
uint32_t last_l3g4200d_time;

extern float V;

void l3g4200d_Init(void)
{
    uint8_t data;
    data = 0x6F;
    HAL_I2C_Mem_Write(&hi2c4,0xD2,0x20,I2C_MEMADD_SIZE_8BIT,&data,1,1000);
    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c4,0xD2,0x23,I2C_MEMADD_SIZE_8BIT,&data,1,1000);
}

int16_t l3g4200d_GetGyroZ(void)
{
    uint8_t buf[2];
    HAL_I2C_Mem_Read(&hi2c4,0xD2,0x2C | 0x80,I2C_MEMADD_SIZE_8BIT,buf,2,1000);
    return (int16_t)((buf[1] << 8) | buf[0]);
}

void l3g4200d_Calibrate()
{
    int32_t sum = 0;
    for(int i = 0; i < 1000; i++)
    {
        sum += l3g4200d_GetGyroZ();
    }
    gyro_offset = sum / 1000.0f;
    last_l3g4200d_time = HAL_GetTick();
}

void l3g4200d_Update(void)
{
    uint32_t now = HAL_GetTick();
    if(now - last_l3g4200d_time < 10)
    {
        return;
    }
    float dt =(now - last_l3g4200d_time) / 1000.0f;
    last_l3g4200d_time = now;
    int16_t gyro_raw;
    gyro_raw = l3g4200d_GetGyroZ();
    gyro_raw -= gyro_offset;
    if(gyro_raw < 20 && gyro_raw > -20)
    {
        gyro_raw = 0;
    }
    float gyro_dps =gyro_raw * 0.00875f;
    angle += gyro_dps * dt;
    V = angle;
}

void l34200d_zero(void)
{
	angle = 0;
}
