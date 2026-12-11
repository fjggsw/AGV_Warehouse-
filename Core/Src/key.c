#include "key.h"
#include "gpio.h"
#include "status.h"

uint8_t key_now;
uint8_t key_last = GPIO_PIN_RESET;
uint8_t state = GPIO_PIN_RESET;
uint32_t last_time = 0;
const uint32_t debounce = 40;

void loop()
{
    key_now = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);
    if(key_now == GPIO_PIN_SET && key_last == GPIO_PIN_RESET)
    {
        if(HAL_GetTick() - last_time >= debounce)
        {
            state = !state;
            last_time = HAL_GetTick();
        }
    }
    key_last = key_now;
}
