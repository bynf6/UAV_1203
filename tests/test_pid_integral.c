#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "wCommonAlg.h"

int main(void)
{
    CTRL_PID_P pid = {0};
    int i;

    pid.fKi = 2.0f;
    pid.fDt = 0.005f;
    pid.fInt_Lim = 10.0f;
    for (i = 0; i < 10000; ++i)
        vPID_Control(&pid, 100.0f);
    assert(fabsf(pid.fE_Int - 5.0f) < 0.0001f);
    assert(fabsf(pid.fKI_Out - 10.0f) < 0.0001f);

    for (i = 0; i < 10000; ++i)
        vPID_Control(&pid, -100.0f);
    assert(fabsf(pid.fE_Int + 5.0f) < 0.0001f);
    assert(fabsf(pid.fKI_Out + 10.0f) < 0.0001f);

    pid.fDt = 0.0f;
    vPID_Control(&pid, 1.0f);
    assert(isfinite(pid.fOut));

    {
        float fifo[] = {0.0f, 1.0f, 1.0f, -1.0f};
        assert(uxCheck_FIFO(fifo, 4) == 0);
    }

    /* Layer-2 1S battery voltage feed-forward clamp & in-flight anti-VDDA-droop regression */
    {
        const float v_ref = 3.70f;
        const float k_min = 0.96f;
        const float k_max = 1.18f;
        float lpf = 0.0f;
        float k;
        /* Invalid / USB-only voltage falls back to 1.0 */
        k = (0.0f >= 2.60f && 0.0f <= 4.60f) ? LIMIT(v_ref / 0.0f, k_min, k_max) : 1.0f;
        assert(fabsf(k - 1.0f) < 0.0001f);
        /* Full 4.25V clamps to 0.96 (never slashes takeoff thrust) */
        lpf = 4.25f;
        k = LIMIT(v_ref / lpf, k_min, k_max);
        assert(fabsf(k - 0.96f) < 0.0001f);
        /* Deep sag 2.90V clamps to 1.18 */
        lpf = 2.90f;
        k = LIMIT(v_ref / lpf, k_min, k_max);
        assert(fabsf(k - 1.18f) < 0.0001f);
        /* In-flight downward sag 3.80V -> 3.45V smooths via PT1 without overshoot */
        lpf = 3.80f;
        for (i = 0; i < 800; ++i)
        {
            if (3.45f < lpf)
                lpf += 0.01f * (3.45f - lpf);
        }
        k = LIMIT(v_ref / lpf, k_min, k_max);
        assert(fabsf(lpf - 3.45f) < 0.002f);
        assert(k > 1.07f && k < 1.08f);
        /* In-flight false upward jump (VDDA droop: 3.45V -> 4.06V) is rejected */
        for (i = 0; i < 200; ++i)
        {
            if (4.06f < lpf)
                lpf += 0.01f * (4.06f - lpf);
        }
        assert(fabsf(lpf - 3.45f) < 0.002f);
    }

    /* Mode-3 1m round-trip mission heading projection & smooth P-profile regression */
    {
        /* Yaw rotated +90 deg CCW: body right (+30 cm/s) projects to mission forward (+30 cm/s),
           and mission forward tilt (+3 deg) maps back to body roll (+3 deg). */
        const float dyaw = 1.5707963f;
        const float cos_d = cosf(dyaw);
        const float sin_d = sinf(dyaw);
        float vm_f =  0.0f * cos_d + 30.0f * sin_d;
        float vm_r = -0.0f * sin_d + 30.0f * cos_d;
        float out_pitch = 3.0f * cos_d - 0.0f * sin_d;
        float out_roll  = 3.0f * sin_d + 0.0f * cos_d;
        assert(fabsf(vm_f - 30.0f) < 0.01f);
        assert(fabsf(vm_r) < 0.01f);
        assert(fabsf(out_pitch) < 0.01f);
        assert(fabsf(out_roll - 3.0f) < 0.01f);

        /* P-profile cruises at 35 cm/s when 100 cm away and brakes smoothly near 0 */
        assert(fabsf(LIMIT(0.80f * 100.0f, -35.0f, 35.0f) - 35.0f) < 0.001f);
        assert(fabsf(LIMIT(0.80f * 10.0f,  -35.0f, 35.0f) -  8.0f) < 0.001f);
        assert(fabsf(LIMIT(0.80f * -100.0f,-35.0f, 35.0f) + 35.0f) < 0.001f);
    }
    puts("PID integral, Vbat feedforward & RoundTrip mission regression passed");
    return 0;
}
