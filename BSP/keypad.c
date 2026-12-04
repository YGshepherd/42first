#include "keypad.h"

#include <stdio.h>

static keypad_tx_fn tx_callback;
static uint8_t mode;
static uint8_t field;
static uint8_t digits;
static uint8_t first_digit;
static int amplitude_mm;
static int period_ms;
static int radius_mm;
static uint8_t complete;
static uint8_t g_seen;
static uint16_t sequence;
static uint32_t last_tx_ms;

static char key_character(uint8_t key_id)
{
    static const char keys[17] = {
        0, 0, 0, 0, 0, '7', '8', '9', '#',
        '4', '5', '6', '*', '1', '2', '3', '0'
    };

    return (key_id >= 1U && key_id <= 16U) ? keys[key_id] : 0;
}

static uint8_t parameters_ready(void)
{
    if (mode == KP_MODE_TARGET || mode == KP_MODE_TRACK)
    {
        return 1U;
    }
    if (digits != 0U)
    {
        return 0U;
    }
    if (mode == KP_MODE_SINE)
    {
        return field >= 2U &&
               amplitude_mm >= 10 && amplitude_mm <= 30 &&
               period_ms >= 1000 && period_ms <= 2000;
    }
    if (mode == KP_MODE_CIRCLE)
    {
        return field >= 1U && radius_mm >= 30 && radius_mm <= 80;
    }
    return 0U;
}

static void emit(uint8_t is_complete, uint32_t now_ms)
{
    char body[48];
    uint8_t frame[64];
    uint8_t checksum = 0U;
    int body_length;
    int frame_length;

    body_length = snprintf(body, sizeof(body), "K,%u,%u,%d,%d,%d,%u",
                           (unsigned)sequence, (unsigned)mode,
                           amplitude_mm, period_ms, radius_mm,
                           is_complete ? 1U : 0U);
    if (body_length <= 0 || body_length >= (int)sizeof(body))
    {
        return;
    }

    for (int i = 0; i < body_length; i++)
    {
        checksum ^= (uint8_t)body[i];
    }
    frame_length = snprintf((char *)frame, sizeof(frame), "$%s*%02X\r\n",
                            body, (unsigned)checksum);
    if (frame_length <= 0 || frame_length >= (int)sizeof(frame))
    {
        return;
    }

    if (tx_callback != NULL)
    {
        tx_callback(frame, (uint16_t)frame_length);
    }
    last_tx_ms = now_ms;
    complete = is_complete;
}

static void clear_entry(void)
{
    field = 0U;
    digits = 0U;
    first_digit = 0U;
    amplitude_mm = 0;
    period_ms = 0;
    radius_mm = 0;
    complete = 0U;
    g_seen = 0U;
}

void keypad_init(keypad_tx_fn tx)
{
    tx_callback = tx;
    mode = KP_MODE_NONE;
    sequence = 0U;
    last_tx_ms = 0U;
    clear_entry();
}

void keypad_event(uint8_t key_id, uint32_t now_ms)
{
    char key;

    if (key_id < 1U || key_id > 16U)
    {
        return;
    }

    if (key_id <= 4U)
    {
        mode = key_id;
        clear_entry();
        sequence++;
        emit(0U, now_ms);
        return;
    }

    key = key_character(key_id);
    if (key == '#')
    {
        clear_entry();
        sequence++;
        emit(0U, now_ms);
        return;
    }
    if (key == '*')
    {
        sequence++;
        g_seen = 0U;
        emit(parameters_ready(), now_ms);
        return;
    }
    if (key < '0' || key > '9' ||
        mode == KP_MODE_NONE || mode == KP_MODE_TARGET || mode == KP_MODE_TRACK)
    {
        return;
    }

    if (digits == 0U)
    {
        first_digit = (uint8_t)(key - '0');
        digits = 1U;
    }
    else
    {
        int value = first_digit * 10 + (key - '0');
        digits = 0U;
        if (mode == KP_MODE_SINE)
        {
            if (field == 0U)
            {
                amplitude_mm = value;
                field = 1U;
            }
            else if (field == 1U)
            {
                period_ms = value * 100;
                field = 2U;
            }
        }
        else if (mode == KP_MODE_CIRCLE && field == 0U)
        {
            radius_mm = value;
            field = 1U;
        }
    }

    sequence++;
    emit(0U, now_ms);
}

void keypad_tick(uint32_t now_ms)
{
    if (!complete || g_seen ||
        (uint32_t)(now_ms - last_tx_ms) < KEYPAD_RESEND_MS)
    {
        return;
    }
    emit(1U, now_ms);
}

void keypad_notify_g(void)
{
    g_seen = 1U;
}

uint8_t keypad_mode(void)
{
    return mode;
}

uint8_t keypad_is_complete(void)
{
    return complete;
}
