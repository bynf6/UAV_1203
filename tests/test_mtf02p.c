#include "wMTF02P.h"
#include <assert.h>
#include <string.h>

static unsigned make_frame(unsigned char *f, unsigned char id, unsigned char seq)
{
    unsigned i;
    unsigned char sum = 0;
    memset(f, 0, 27);
    f[0] = 0xef; f[1] = 1; f[2] = 2; f[3] = id; f[4] = seq; f[5] = 20;
    f[6] = 42; f[10] = 0xe8; f[11] = 3;
    f[18] = 0x64; f[19] = 0x00; f[20] = 0x9c; f[21] = 0xff;
    f[22] = 90;
    for (i = 0; i < 26; ++i) sum = (unsigned char)(sum + f[i]);
    f[26] = sum;
    return 27;
}

static unsigned feed(MTF02P_Parser *p, const unsigned char *f, unsigned n, MTF02P_Sample *s)
{
    unsigned i, decoded = 0;
    for (i = 0; i < n; ++i) decoded += MTF02P_Feed(p, f[i], s);
    return decoded;
}

int main(void)
{
    MTF02P_Parser p;
    MTF02P_Sample s;
    unsigned char f[27], bad[27], noise[] = {0, 1, 2, 0xef, 0xff};
    MTF02P_Init(&p);
    make_frame(f, 0x51, 1);
    assert(feed(&p, noise, 3, &s) == 0);
    assert(feed(&p, f, 13, &s) == 0);
    assert(feed(&p, f + 13, 14, &s) == 1);
    assert(s.distance_mm == 1000 && s.time_ms == 42);
    assert(s.flow_vel_x == 100 && s.flow_vel_y == -100 && s.flow_quality == 90);
    {
        float vx = 0, vy = 0;
        assert(MTF02P_Velocity(&s, &vx, &vy) == 1);
        assert(vx > 0.999f && vx < 1.001f);
        assert(vy > 0.999f && vy < 1.001f);
        s.distance_mm = 0;
        assert(MTF02P_Velocity(&s, &vx, &vy) == 0);
        s.distance_mm = 1000;
        s.flow_status = 1;
        assert(MTF02P_Velocity(&s, &vx, &vy) == 0);
    }
    memcpy(bad, f, 27); bad[18] ^= 1;
    assert(feed(&p, bad, 27, &s) == 0 && p.checksum_error_count == 1);
    make_frame(f, 0x51, 3);
    assert(feed(&p, f, 27, &s) == 1 && p.sequence_gap_count == 1);
    make_frame(f, 0x52, 4);
    assert(feed(&p, f, 27, &s) == 0);
    make_frame(f, 0x51, 5); f[10] = f[11] = 0;
    { unsigned i; f[26] = 0; for (i = 0; i < 26; ++i) f[26] = (unsigned char)(f[26] + f[i]); }
    assert(feed(&p, f, 27, &s) == 1 && s.distance_mm == 0);
    f[5] = 65;
    assert(feed(&p, f, 6, &s) == 0 && p.frame_error_count == 1);
    make_frame(f, 0x51, 6);
    assert(feed(&p, f, 27, &s) == 1);
    return 0;
}
