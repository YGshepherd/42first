#include "protocol_parser.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define RX_QUEUE_SIZE  256U
#define LINE_SIZE      96U
#define VISION_FIELDS  15U
#define GCODE_FIELDS   7U

static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint32_t rx_overflow_generation;
static uint32_t handled_overflow_generation;
static volatile uint8_t parser_fault;
static uint8_t rx_queue[RX_QUEUE_SIZE];
static char line[LINE_SIZE];
static uint16_t line_length;
static uint8_t discarding_line;
static vision_frame_t latest_vision;
static gcode_frame_t latest_gcode;
static vision_stats_t parser_stats;
static int16_t last_g_yaw_cdeg;
static int16_t last_g_pitch_cdeg;

void vision_rx_byte(uint8_t byte)
{
    uint16_t next = (uint16_t)((rx_head + 1U) % RX_QUEUE_SIZE);

    if (next == rx_tail)
    {
        rx_overflow_generation++;
        return;
    }

    rx_queue[rx_head] = byte;
    rx_head = next;
}

static int parse_integer(const char *text, long minimum, long maximum, long *out)
{
    char *end;
    long value;

    if (text == NULL || text[0] == '\0' || out == NULL)
    {
        return 0;
    }

    errno = 0;
    value = strtol(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0' ||
        value < minimum || value > maximum)
    {
        return 0;
    }

    *out = value;
    return 1;
}

static int split_fields(char *body, char **fields, uint8_t expected)
{
    uint8_t count = 0U;
    char *cursor = body;

    while (count < expected)
    {
        char *comma;

        if (cursor == NULL || *cursor == '\0')
        {
            return 0;
        }

        fields[count++] = cursor;
        comma = strchr(cursor, ',');
        if (count == expected)
        {
            return comma == NULL;
        }
        if (comma == NULL)
        {
            return 0;
        }

        *comma = '\0';
        cursor = comma + 1;
    }

    return 0;
}

static int parse_hex_byte(const char *text, uint8_t *value)
{
    uint8_t result = 0U;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        char ch = text[i];
        uint8_t digit;

        if (ch >= '0' && ch <= '9')
        {
            digit = (uint8_t)(ch - '0');
        }
        else if (ch >= 'A' && ch <= 'F')
        {
            digit = (uint8_t)(ch - 'A' + 10);
        }
        else if (ch >= 'a' && ch <= 'f')
        {
            digit = (uint8_t)(ch - 'a' + 10);
        }
        else
        {
            return 0;
        }

        result = (uint8_t)((result << 4) | digit);
    }

    *value = result;
    return 1;
}

static int parse_g(char *body, uint32_t now_ms)
{
    char *fields[GCODE_FIELDS];
    gcode_frame_t parsed = {0};
    long value;

    if (!split_fields(body, fields, GCODE_FIELDS) ||
        strcmp(fields[0], "G") != 0 ||
        !parse_integer(fields[1], 0L, 65535L, &value))
    {
        return 0;
    }
    parsed.seq = (uint16_t)value;

    if (!parse_integer(fields[2], 1L, 4L, &value))
    {
        return 0;
    }
    parsed.mode = (uint8_t)value;

    if (!parse_integer(fields[3], -32768L, 32767L, &value))
    {
        return 0;
    }
    parsed.yaw_cdeg = (int16_t)value;

    if (!parse_integer(fields[4], -32768L, 32767L, &value))
    {
        return 0;
    }
    parsed.pitch_cdeg = (int16_t)value;

    if (!parse_integer(fields[5], 0L, 1L, &value))
    {
        return 0;
    }
    parsed.laser = (uint8_t)value;

    if (!parse_integer(fields[6], 0L, 255L, &value))
    {
        return 0;
    }
    parsed.flags = (uint8_t)value;
    parsed.last_ms = now_ms;
    latest_gcode = parsed;
    return 1;
}

static int parse_v(char *body, uint32_t now_ms)
{
    char *fields[VISION_FIELDS];
    long value;

    if (!split_fields(body, fields, VISION_FIELDS) ||
        strcmp(fields[0], "V") != 0 ||
        !parse_integer(fields[1], 0L, 65535L, &value))
    {
        return 0;
    }
    latest_vision.seq = (uint16_t)value;

    if (!parse_integer(fields[2], 0L, 255L, &value)) return 0;
    latest_vision.state = (uint8_t)value;
    if (!parse_integer(fields[3], -32768L, 32767L, &value)) return 0;
    latest_vision.id = (int16_t)value;

    if (strlen(fields[4]) >= sizeof(latest_vision.cls) ||
        strlen(fields[5]) >= sizeof(latest_vision.color))
    {
        return 0;
    }
    strcpy(latest_vision.cls, fields[4]);
    strcpy(latest_vision.color, fields[5]);

    if (!parse_integer(fields[6], -32768L, 32767L, &value)) return 0;
    latest_vision.u = (int16_t)value;
    if (!parse_integer(fields[7], -32768L, 32767L, &value)) return 0;
    latest_vision.v = (int16_t)value;
    if (!parse_integer(fields[8], -32768L, 32767L, &value)) return 0;
    latest_vision.ex_cdeg = (int16_t)value;
    if (!parse_integer(fields[9], -32768L, 32767L, &value)) return 0;
    latest_vision.ey_cdeg = (int16_t)value;
    if (!parse_integer(fields[10], -32768L, 32767L, &value)) return 0;
    latest_vision.yaw_cdeg = (int16_t)value;
    if (!parse_integer(fields[11], -32768L, 32767L, &value)) return 0;
    latest_vision.pitch_cdeg = (int16_t)value;
    if (!parse_integer(fields[12], 0L, 65535L, &value)) return 0;
    latest_vision.conf_milli = (uint16_t)value;
    if (!parse_integer(fields[13], 0L, 65535L, &value)) return 0;
    latest_vision.age_ms = (uint16_t)value;
    if (!parse_integer(fields[14], 0L, 255L, &value)) return 0;
    latest_vision.valid = (uint8_t)(value & 0x01L);
    latest_vision.search = (uint8_t)((value >> 1) & 0x01L);
    latest_vision.last_ms = now_ms;
    return 1;
}

static int parse_line(uint32_t now_ms)
{
    char *star;
    uint8_t expected;
    uint8_t checksum = 0U;
    char *body;

    line[line_length] = '\0';
    if (line_length > 0U && line[line_length - 1U] == '\r')
    {
        line[--line_length] = '\0';
    }

    star = strrchr(line, '*');
    if (star == NULL || strlen(star + 1) != 2U ||
        !parse_hex_byte(star + 1, &expected))
    {
        goto invalid;
    }

    for (char *p = line + 1; p < star; p++)
    {
        checksum ^= (uint8_t)*p;
    }
    if (checksum != expected)
    {
        goto invalid;
    }

    *star = '\0';
    body = line + 1;
    if (strncmp(body, "G,", 2U) == 0 && parse_g(body, now_ms))
    {
        parser_stats.rx_ok++;
        parser_stats.last_g_seq = latest_gcode.seq;
        last_g_yaw_cdeg = latest_gcode.yaw_cdeg;
        last_g_pitch_cdeg = latest_gcode.pitch_cdeg;
        return FRAME_G;
    }
    if (strncmp(body, "V,", 2U) == 0 && parse_v(body, now_ms))
    {
        parser_stats.rx_ok++;
        return FRAME_V;
    }

invalid:
    parser_stats.rx_err++;
    parser_fault = 1U;
    return FRAME_NONE;
}

int vision_poll(uint32_t now_ms)
{
    if (rx_overflow_generation != handled_overflow_generation)
    {
        uint16_t head = rx_head;
        rx_tail = head;
        handled_overflow_generation = rx_overflow_generation;
        line_length = 0U;
        discarding_line = 0U;
        parser_fault = 1U;
        return FRAME_NONE;
    }

    while (rx_tail != rx_head)
    {
        uint8_t byte = rx_queue[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_QUEUE_SIZE);

        if (byte == '$')
        {
            line_length = 0U;
            line[line_length++] = '$';
            discarding_line = 0U;
            continue;
        }
        if (line_length == 0U || discarding_line)
        {
            if (byte == '\n')
            {
                discarding_line = 0U;
            }
            continue;
        }
        if (byte == '\n')
        {
            int result = parse_line(now_ms);
            line_length = 0U;
            return result;
        }
        if (line_length >= LINE_SIZE - 1U)
        {
            line_length = 0U;
            discarding_line = 1U;
            parser_stats.rx_err++;
            parser_fault = 1U;
            return FRAME_NONE;
        }
        line[line_length++] = (char)byte;
    }

    return FRAME_NONE;
}

int vision_get(vision_frame_t *out, uint32_t now_ms)
{
    if (out == NULL ||
        (uint32_t)(now_ms - latest_vision.last_ms) > VISION_TIMEOUT_MS)
    {
        if (out != NULL)
        {
            latest_vision.valid = 0U;
            *out = latest_vision;
        }
        return 0;
    }

    *out = latest_vision;
    return out->valid;
}

int gcode_get(gcode_frame_t *out, uint32_t now_ms)
{
    if (out == NULL)
    {
        return 0;
    }

    *out = latest_gcode;
    if ((uint32_t)(now_ms - latest_gcode.last_ms) > GCODE_TIMEOUT_MS ||
        !(latest_gcode.flags & GFLAG_VALID) ||
        (latest_gcode.flags & GFLAG_FAULT))
    {
        out->laser = 0U;
        return 0;
    }
    return 1;
}

void vision_get_stats(vision_stats_t *out)
{
    if (out != NULL)
    {
        *out = parser_stats;
        out->overflow = rx_overflow_generation;
    }
}

void vision_get_last_g_angles(int16_t *yaw_cdeg, int16_t *pitch_cdeg)
{
    if (yaw_cdeg != NULL)
    {
        *yaw_cdeg = last_g_yaw_cdeg;
    }
    if (pitch_cdeg != NULL)
    {
        *pitch_cdeg = last_g_pitch_cdeg;
    }
}

uint8_t vision_take_fault(void)
{
    uint8_t fault = parser_fault;
    parser_fault = 0U;
    return fault;
}

void vision_reset(void)
{
    rx_head = 0U;
    rx_tail = 0U;
    handled_overflow_generation = rx_overflow_generation;
    parser_fault = 0U;
    line_length = 0U;
    discarding_line = 0U;
    memset(line, 0, sizeof(line));
    memset(&latest_vision, 0, sizeof(latest_vision));
    memset(&latest_gcode, 0, sizeof(latest_gcode));
}
