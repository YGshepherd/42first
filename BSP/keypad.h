#ifndef KEYPAD_H
#define KEYPAD_H

#include <stdint.h>

#define KP_MODE_NONE    0U
#define KP_MODE_TARGET  1U
#define KP_MODE_SINE    2U
#define KP_MODE_CIRCLE  3U
#define KP_MODE_TRACK   4U

#define KEYPAD_RESEND_MS 500U

typedef void (*keypad_tx_fn)(const uint8_t *data, uint16_t len);

void keypad_init(keypad_tx_fn tx);
void keypad_event(uint8_t key_id, uint32_t now_ms);
void keypad_tick(uint32_t now_ms);
void keypad_notify_g(void);
uint8_t keypad_mode(void);
uint8_t keypad_is_complete(void);
void keypad_stm32_poll(uint32_t now_ms);

#endif
