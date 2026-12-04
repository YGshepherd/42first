#ifndef PROTOCOL_PARSER_H
#define PROTOCOL_PARSER_H

#include <stdint.h>

#define GCODE_TIMEOUT_MS   100U
#define VISION_TIMEOUT_MS  200U
#define FRAME_NONE         0
#define FRAME_V            1
#define FRAME_G            2
#define FRAME_INVALID      3
#define MODE_TARGET        1U
#define MODE_SINE          2U
#define MODE_CIRCLE        3U
#define MODE_HOME          4U
#define GFLAG_VALID        0x01U
#define GFLAG_FAULT        0x02U

typedef struct
{
    uint16_t seq;
    uint8_t state;
    int16_t id;
    char cls[13];
    char color[9];
    int16_t u;
    int16_t v;
    int16_t ex_cdeg;
    int16_t ey_cdeg;
    int16_t yaw_cdeg;
    int16_t pitch_cdeg;
    uint16_t conf_milli;
    uint16_t age_ms;
    uint8_t valid;
    uint8_t search;
    uint32_t last_ms;
} vision_frame_t;

typedef struct
{
    uint16_t seq;
    uint8_t mode;
    int16_t yaw_cdeg;
    int16_t pitch_cdeg;
    uint8_t laser;
    uint8_t flags;
    uint32_t last_ms;
} gcode_frame_t;

typedef struct
{
    uint32_t rx_ok;
    uint32_t rx_err;
    uint32_t overflow;
    uint16_t last_g_seq;
} vision_stats_t;

void vision_rx_byte(uint8_t byte);
int vision_poll(uint32_t now_ms);
int vision_get(vision_frame_t *out, uint32_t now_ms);
int gcode_get(gcode_frame_t *out, uint32_t now_ms);
void vision_get_stats(vision_stats_t *out);
void vision_get_last_g_angles(int16_t *yaw_cdeg, int16_t *pitch_cdeg);
uint8_t vision_take_fault(void);
void vision_reset(void);

#endif
