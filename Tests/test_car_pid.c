#include "Pid.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned pid_failures;

static void check_pid(float actual, float expected, const char *scenario)
{
    if (!isfinite(actual) || fabsf(actual - expected) > 0.02f)
    {
        fprintf(stderr, "%s: expected %.6g, got %.6g\n", scenario, expected, actual);
        pid_failures++;
    }
}

static void test_saturation_recovery(void)
{
    Car_PidInc_Struct p;
    int sign;
    unsigned i;

    for (sign = -1; sign <= 1; sign += 2)
    {
        assert(Car_PidInc_init(&p, 100.0f, 1.0f, 0.0f, 1000.0f));
        for (i = 0; i < 4U; i++)
            check_pid(Car_PidInc_update(&p, sign * 100.0f, 0.0f),
                      sign * 1000.0f, "hold saturated output");
        check_pid(p.integral, 0.0f, "saturation must reject integration");
        for (i = 0; i < 4U; i++)
            check_pid(Car_PidInc_update(&p, 0.0f, 0.0f), 0.0f,
                      "zero demand after saturation");
        assert(!p.fault);
    }
}

static void test_rejected_integration(void)
{
    Car_PidInc_Struct p;
    int sign;

    for (sign = -1; sign <= 1; sign += 2)
    {
        assert(Car_PidInc_init(&p, 1.0f, 2.0f, 0.0f, 100.0f));
        check_pid(Car_PidInc_update(&p, sign * 40.0f, 0.0f),
                  sign * 40.0f, "rejected integral must not reach output");
        check_pid(p.integral, 0.0f, "rejected integral state");
        check_pid(Car_PidInc_update(&p, 0.0f, 0.0f), 0.0f,
                  "rejected integral must not leave residual output");
    }
}

static void test_integral_limit(void)
{
    Car_PidInc_Struct p;
    unsigned i;

    assert(Car_PidInc_init(&p, 0.0f, 1.0f, 0.0f, 100.0f));
    assert(Car_PidInc_configure(&p, 1.0f, 0.02f, 0.5f, 0.0f, 0.0f, 0.0f));
    check_pid(Car_PidInc_update(&p, 30.0f, 0.0f), 30.0f, "pure I first step");
    for (i = 0; i < 5U; i++)
        check_pid(Car_PidInc_update(&p, 30.0f, 0.0f), 50.0f, "pure I cap");
    check_pid(Car_PidInc_update(&p, 0.0f, 0.0f), 50.0f, "pure I hold");
    check_pid(Car_PidInc_update(&p, -20.0f, 0.0f), 30.0f, "pure I unwind");
    check_pid(Car_PidInc_update(&p, -30.0f, 0.0f), 0.0f, "pure I return to zero");
}

static void test_reset_and_faults(void)
{
    Car_PidInc_Struct p, saved;

    assert(Car_PidInc_init(&p, 100.0f, 1.0f, 0.0f, 1000.0f));
    (void)Car_PidInc_update(&p, 100.0f, 0.0f);
    Car_PidInc_reset(&p);
    check_pid(Car_PidInc_update(&p, 1.0f, 0.0f), 101.0f, "reset clears all history");

    saved = p;
    assert(!Car_PidInc_configure(&p, 1.0f, 0.02f, 1.0f, NAN, 0.0f, 0.0f));
    assert(memcmp(&p, &saved, sizeof(p)) == 0);

    assert(Car_PidInc_configure(&p, 0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f));
    check_pid(Car_PidInc_update(&p, 1.0f, 0.0f), 51.0f, "configure clears history");

    assert(Car_PidInc_update(&p, NAN, 0.0f) == 0.0f && p.fault);
    assert(Car_PidInc_update(&p, 1.0f, 0.0f) == 0.0f && p.fault);
    Car_PidInc_reset(&p);
    check_pid(Car_PidInc_update(&p, 1.0f, 0.0f), 51.0f, "reset recovers fault");

    assert(Car_PidInc_update_dt(&p, 1.0f, 0.0f, 0.0f, 0.0f) == 0.0f && p.fault);
    Car_PidInc_reset(&p);
    assert(Car_PidInc_update(&p, 0.0f, INFINITY) == 0.0f && p.fault);
    assert(!Car_PidInc_init(&p, -1.0f, 0.0f, 0.0f, 1000.0f) && p.fault);
}

static void test_terms_and_timing(void)
{
    Car_PidInc_Struct p, q;
    float x = 0.0f, y = 0.0f;
    unsigned i;

    assert(Car_PidInc_init(&p, 0.0f, 0.01f, 0.0f, 1000.0f));
    assert(Car_PidInc_init(&q, 0.0f, 0.01f, 0.0f, 1000.0f));
    for (i = 0; i < 200U; i++) x = Car_PidInc_update_dt(&p, 100.0f, 0.0f, 0.0f, 0.005f);
    for (i = 0; i < 100U; i++) y = Car_PidInc_update_dt(&q, 100.0f, 0.0f, 0.0f, 0.010f);
    check_pid(x, 200.0f, "5 ms integration");
    check_pid(y, 200.0f, "10 ms integration");

    /* 线性死区 + 速度 + 加速度前馈：正反转对称，零目标不输出死区偏置。 */
    assert(Car_PidInc_init(&p, 0.0f, 0.0f, 0.0f, 5000.0f));
    assert(Car_PidInc_configure(&p, 1.0f, 0.02f, 1.0f, 223.5f, 10.95f, 0.1f));
    check_pid(Car_PidInc_update_dt(&p, 0.0f, 0.0f, 0.0f, 0.005f), 0.0f, "ff zero target");
    check_pid(Car_PidInc_update_dt(&p, 150.0f, 150.0f, 50.0f, 0.005f),
              223.5f + 10.95f * 150.0f + 5.0f, "forward linear ff");
    check_pid(Car_PidInc_update_dt(&p, -150.0f, -150.0f, -50.0f, 0.005f),
              -(223.5f + 10.95f * 150.0f + 5.0f), "reverse linear ff");

    /* 微分只作用于滤波后的实测值：目标阶跃无微分冲击。 */
    assert(Car_PidInc_init(&p, 0.0f, 0.0f, 50.0f, 1000.0f));
    check_pid(Car_PidInc_update(&p, 0.0f, 0.0f), 0.0f, "initial derivative");
    check_pid(Car_PidInc_update(&p, 100.0f, 0.0f), 0.0f, "no setpoint derivative kick");
    check_pid(Car_PidInc_update(&p, 100.0f, 1.0f), -10.0f, "filtered measurement derivative");
    for (i = 0; i < 100U; i++)
        assert(fabsf(Car_PidInc_update(&p, 0.0f, (i & 1U) ? 1.0f : -1.0f)) < 30.0f);
}

static void test_periodic_no_drift(void)
{
    Car_PidInc_Struct p;
    float target[16] = {0}, measure[16] = {0}, acceleration[16] = {0};
    unsigned seed = 12345U, i, cycle;

    assert(Car_PidInc_init(&p, 12.0f, 0.0f, 0.0f, 1000.0f));
    assert(Car_PidInc_configure(&p, 0.65f, 0.02f, 0.6f, 20.0f, 1.2f, 0.1f));
    for (i = 0; i < 15U; i++)
    {
        seed = seed * 1664525U + 1013904223U;
        target[i] = (float)((int)(seed % 361U) - 180);
        seed = seed * 1664525U + 1013904223U;
        measure[i] = (float)((int)(seed % 361U) - 180);
        seed = seed * 1664525U + 1013904223U;
        acceleration[i] = (float)((int)(seed % 401U) - 200);
    }
    for (cycle = 0; cycle < 10000U; cycle++)
        for (i = 0; i < 16U; i++)
            (void)Car_PidInc_update_dt(&p, target[i], measure[i], acceleration[i], 0.005f);
    check_pid(p.last_output, 0.0f, "periodic input must not accumulate output drift");
    assert(!p.fault);
}

int main(void)
{
    test_saturation_recovery();
    test_rejected_integration();
    test_integral_limit();
    test_reset_and_faults();
    test_terms_and_timing();
    test_periodic_no_drift();

    if (pid_failures)
    {
        fprintf(stderr, "speed PI controller: %u failed checks\n", pid_failures);
        return 1;
    }
    puts("lightweight speed PI controller: all checks passed");
    return 0;
}
