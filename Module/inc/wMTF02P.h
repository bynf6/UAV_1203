#ifndef WMTF02P_H
#define WMTF02P_H

#include <stdint.h>

/* Micolink RANGE_SENSOR (0x51), wire format is little endian. */
typedef struct {
    uint32_t time_ms;
    uint32_t distance_mm;
    uint8_t strength;
    uint8_t precision;
    uint8_t tof_status;
    int16_t flow_vel_x;
    int16_t flow_vel_y;
    uint8_t flow_quality;
    uint8_t flow_status;
    uint8_t seq;
} MTF02P_Sample;

typedef struct {
    uint8_t frame[71];
    uint8_t count;
    uint8_t expected;
    uint8_t have_seq;
    uint8_t last_seq;
    uint32_t valid_frame_count;
    uint32_t checksum_error_count;
    uint32_t frame_error_count;
    uint32_t unknown_message_count;
    uint32_t sequence_gap_count;
} MTF02P_Parser;

void MTF02P_Init(MTF02P_Parser *parser);
/* Returns 1 only when a complete, checksum-valid 0x51 sample is decoded. */
uint8_t MTF02P_Feed(MTF02P_Parser *parser, uint8_t byte, MTF02P_Sample *sample);
/* Output m/s in the existing flight-controller XY axis convention. */
uint8_t MTF02P_Velocity(const MTF02P_Sample *sample, float *vx, float *vy);

#endif
