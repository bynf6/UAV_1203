#include "wMTF02P.h"
#include <string.h>

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void MTF02P_Init(MTF02P_Parser *parser)
{
    if (parser != 0)
        memset(parser, 0, sizeof(*parser));
}

static void resync(MTF02P_Parser *parser)
{
    /* Preserve a trailing header byte, then let the next bytes define length. */
    if (parser->count != 0 && parser->frame[parser->count - 1] == 0xEF) {
        parser->frame[0] = 0xEF;
        parser->count = 1;
    } else {
        parser->count = 0;
    }
    parser->expected = 0;
}

uint8_t MTF02P_Feed(MTF02P_Parser *parser, uint8_t byte, MTF02P_Sample *sample)
{
    uint8_t i, sum = 0, seq;
    const uint8_t *p;
    if (parser == 0 || sample == 0)
        return 0;
    if (parser->count == 0 && byte != 0xEF)
        return 0;

    if (parser->count >= sizeof(parser->frame)) {
        parser->frame_error_count++;
        resync(parser);
        return 0;
    }

    parser->frame[parser->count++] = byte;
    if (parser->count == 6) {
        if (parser->frame[5] > 64) {
            parser->frame_error_count++;
            resync(parser);
            return 0;
        }
        parser->expected = (uint8_t)(parser->frame[5] + 7);
    }
    if (parser->expected == 0 || parser->count < parser->expected)
        return 0;
    for (i = 0; i < parser->expected - 1; ++i)
        sum = (uint8_t)(sum + parser->frame[i]);
    if (sum != parser->frame[parser->expected - 1]) {
        parser->checksum_error_count++;
        resync(parser);
        return 0;
    }
    if (parser->frame[3] != 0x51) {
        parser->unknown_message_count++;
        parser->count = 0;
        parser->expected = 0;
        return 0;
    }
    if (parser->frame[5] != 20) {
        parser->frame_error_count++;
        resync(parser);
        return 0;
    }
    seq = parser->frame[4];
    if (parser->have_seq && seq != (uint8_t)(parser->last_seq + 1))
        parser->sequence_gap_count++;
    parser->last_seq = seq;
    parser->have_seq = 1;
    p = parser->frame + 6;
    sample->time_ms = read_u32(p);
    sample->distance_mm = read_u32(p + 4);
    sample->strength = p[8];
    sample->precision = p[9];
    sample->tof_status = p[10];
    sample->flow_vel_x = (int16_t)read_u16(p + 12);
    sample->flow_vel_y = (int16_t)read_u16(p + 14);
    sample->flow_quality = p[16];
    sample->flow_status = p[17];
    sample->seq = seq;
    parser->valid_frame_count++;
    parser->count = 0;
    parser->expected = 0;
    return 1;
}

uint8_t MTF02P_Velocity(const MTF02P_Sample *sample, float *vx, float *vy)
{
    float height_m;
    if (sample == 0 || vx == 0 || vy == 0)
        return 0;
    if (sample->distance_mm < 80U || sample->distance_mm > 6000U ||
        sample->tof_status != 0 || sample->flow_status != 0 ||
        sample->flow_quality == 0)
        return 0;
    height_m = (float)sample->distance_mm * 0.001f;
    *vx = (float)sample->flow_vel_x * height_m * 0.01f;
    *vy = -(float)sample->flow_vel_y * height_m * 0.01f;
    return 1;
}
