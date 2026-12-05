#include "keypad.h"
#include "main.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} keypad_pin_t;

static const keypad_pin_t rows[4] = {
    {GPIOG, GPIO_PIN_2},
    {GPIOG, GPIO_PIN_4},
    {GPIOG, GPIO_PIN_6},
    {GPIOG, GPIO_PIN_8}
};

static const keypad_pin_t columns[4] = {
    {GPIOG, GPIO_PIN_3},
    {GPIOG, GPIO_PIN_5},
    {GPIOG, GPIO_PIN_7},
    {GPIOC, GPIO_PIN_6}
};

static void keypad_settle(void)
{
    for (volatile uint32_t i = 0U; i < 200U; i++)
    {
        __NOP();
    }
}

__attribute__((weak)) void keypad_debug_hook(uint8_t raw, uint8_t held)
{
    (void)raw;
    (void)held;
}

static uint8_t scan_keypad(void)
{
    for (uint8_t row = 0U; row < 4U; row++)
    {
        for (uint8_t i = 0U; i < 4U; i++)
        {
            HAL_GPIO_WritePin(rows[i].port, rows[i].pin,
                             (i == row) ? GPIO_PIN_RESET : GPIO_PIN_SET);
        }

        keypad_settle();
        for (uint8_t column = 0U; column < 4U; column++)
        {
            if (HAL_GPIO_ReadPin(columns[column].port,
                                 columns[column].pin) == GPIO_PIN_RESET)
            {
                return (uint8_t)(row * 4U + column + 1U);
            }
        }
    }

    return 0U;
}

void keypad_stm32_poll(uint32_t now_ms)
{
    static uint32_t previous_scan_ms;
    static uint8_t previous_raw;
    static uint8_t stable_count;
    static uint8_t held_key;
    uint8_t raw;

    if ((uint32_t)(now_ms - previous_scan_ms) < 10U)
    {
        return;
    }
    previous_scan_ms = now_ms;
    raw = scan_keypad();

    if (raw == previous_raw)
    {
        if (stable_count < 3U)
        {
            stable_count++;
        }
    }
    else
    {
        previous_raw = raw;
        stable_count = 0U;
    }

    if (stable_count < 2U)
    {
        return;
    }
    if (raw == 0U)
    {
        held_key = 0U;
    }
    else if (raw != held_key)
    {
        held_key = raw;
        keypad_event(raw, now_ms);
    }

    /* 每秒上报一次扫描结果（`$D` 帧），用于现场判断按键到底有没有被扫到 */
    {
        static uint32_t last_debug_ms;
        if ((uint32_t)(now_ms - last_debug_ms) >= 1000U)
        {
            last_debug_ms = now_ms;
            keypad_debug_hook(raw, held_key);
        }
    }
}
