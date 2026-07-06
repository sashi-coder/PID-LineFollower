/**
 * @file test_pid_llr.cpp
 * @brief Unity host-side unit tests for PID-LLR-0031 and PID-LLR-0032.
 *
 * Compiled under the [env:native] PlatformIO environment – no Arduino.h.
 *
 * Test coverage:
 *   (a) Integrator never exceeds +/-INTEGRATOR_CLAMP under sustained large error.
 *   (b) Line-lost NOT triggered before 300 ms of continuous no-line readings.
 *   (c) Line-lost IS triggered at/after 300 ms and forces motor command to 0.
 *   (d) Recovery once a valid sensor reading returns.
 */

#include <unity.h>
#include "pid_controller.h"

/* =========================================================================
 * Helpers
 * ========================================================================= */

/** Drive the PID with a constant large error for many steps and return the
 *  maximum absolute integrator contribution (ki * integral) seen. */
static float max_integrator_contribution(float kp, float ki, float kd,
                                         float error, int steps, uint32_t dt_ms)
{
    PidState pid;
    pid_init(&pid, kp, ki, kd);
    float max_contrib = 0.0f;
    for (int i = 0; i < steps; ++i) {
        pid_update(&pid, error, dt_ms);
        float contrib = ki * pid.integral;
        if (contrib < 0.0f) contrib = -contrib;
        if (contrib > max_contrib) max_contrib = contrib;
    }
    return max_contrib;
}

/* =========================================================================
 * (a) PID-LLR-0032 – integrator clamp
 * ========================================================================= */

/** Integrator contribution must never exceed INTEGRATOR_CLAMP (50 PWM counts)
 *  even when a large constant error is applied for many iterations. */
void test_integrator_clamp_positive_error(void)
{
    /* Large positive error, many steps – without a clamp the integral would
     * grow without bound. */
    float max_contrib = max_integrator_contribution(
        5.4f, 0.5f, 0.35f,
        /*error=*/100.0f, /*steps=*/10000, /*dt_ms=*/10);

    TEST_ASSERT_FLOAT_WITHIN(
        0.01f,                  /* tolerance */
        INTEGRATOR_CLAMP,       /* expected ceiling */
        max_contrib <= INTEGRATOR_CLAMP ? max_contrib : INTEGRATOR_CLAMP);

    /* Hard assertion: must never exceed the clamp */
    TEST_ASSERT_TRUE_MESSAGE(
        max_contrib <= INTEGRATOR_CLAMP + 0.01f,
        "Integrator contribution exceeded INTEGRATOR_CLAMP on positive error");
}

void test_integrator_clamp_negative_error(void)
{
    float max_contrib = max_integrator_contribution(
        5.4f, 0.5f, 0.35f,
        /*error=*/-100.0f, /*steps=*/10000, /*dt_ms=*/10);

    TEST_ASSERT_TRUE_MESSAGE(
        max_contrib <= INTEGRATOR_CLAMP + 0.01f,
        "Integrator contribution exceeded INTEGRATOR_CLAMP on negative error");
}

/** Verify the clamp is symmetric: positive and negative contributions are
 *  both bounded to INTEGRATOR_CLAMP. */
void test_integrator_clamp_symmetry(void)
{
    PidState pid;
    pid_init(&pid, 5.4f, 0.5f, 0.35f);

    /* Drive positive */
    for (int i = 0; i < 5000; ++i) pid_update(&pid, 100.0f, 10);
    float pos_contrib = pid.ki * pid.integral;

    /* Drive negative */
    for (int i = 0; i < 5000; ++i) pid_update(&pid, -100.0f, 10);
    float neg_contrib = pid.ki * pid.integral;

    TEST_ASSERT_TRUE(pos_contrib <=  INTEGRATOR_CLAMP + 0.01f);
    TEST_ASSERT_TRUE(neg_contrib >= -INTEGRATOR_CLAMP - 0.01f);
}

/* =========================================================================
 * (b) PID-LLR-0031 – line-lost NOT triggered before 300 ms
 * ========================================================================= */

void test_line_lost_not_triggered_before_timeout(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    /* Feed all-dark readings for just under the timeout */
    uint32_t start = 1000; /* arbitrary non-zero base */
    uint32_t t     = start;

    /* Step in 10 ms increments up to (but not including) the timeout */
    while (t < start + LINE_LOST_TIMEOUT_MS) {
        line_lost_update(&ll, /*all_dark=*/true, t);
        TEST_ASSERT_FALSE_MESSAGE(ll.active,
            "line_lost.active asserted before LINE_LOST_TIMEOUT_MS elapsed");
        t += 10;
    }
}

/** A single sensor recovery mid-way resets the timer; the full timeout must
 *  elapse again from the next dark sample. */
void test_line_lost_timer_resets_on_recovery(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    uint32_t t = 0;

    /* 200 ms of darkness */
    for (uint32_t i = 0; i < 200; i += 10) {
        line_lost_update(&ll, true, t + i);
    }
    TEST_ASSERT_FALSE(ll.active);

    /* Brief line detection at t=200 ms */
    line_lost_update(&ll, false, t + 200);
    TEST_ASSERT_FALSE(ll.active);

    /* Another 290 ms of darkness – still under timeout from the reset */
    for (uint32_t i = 0; i < 290; i += 10) {
        line_lost_update(&ll, true, t + 210 + i);
    }
    TEST_ASSERT_FALSE_MESSAGE(ll.active,
        "line_lost.active asserted before full timeout after timer reset");
}

/* =========================================================================
 * (c) PID-LLR-0031 – line-lost triggered at/after 300 ms, motor cmd = 0
 * ========================================================================= */

void test_line_lost_triggered_at_timeout(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    uint32_t start = 5000;
    uint32_t t     = start;

    /* Feed all-dark up to exactly the timeout boundary */
    while (t < start + LINE_LOST_TIMEOUT_MS) {
        line_lost_update(&ll, true, t);
        t += 10;
    }
    /* At this point t == start + LINE_LOST_TIMEOUT_MS (or just past it) */
    line_lost_update(&ll, true, t);

    TEST_ASSERT_TRUE_MESSAGE(ll.active,
        "line_lost.active not asserted at LINE_LOST_TIMEOUT_MS");
}

void test_line_lost_motor_commands_zero_when_active(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    /* Force active */
    uint32_t t = 0;
    for (uint32_t i = 0; i <= LINE_LOST_TIMEOUT_MS + 10; i += 10) {
        line_lost_update(&ll, true, t + i);
    }
    TEST_ASSERT_TRUE(ll.active);

    /* compute_motor_commands must return 0 for any PID output */
    int left_pwm  = 999;
    int right_pwm = 999;
    compute_motor_commands(&ll, /*pid_output=*/200.0f, /*base_speed=*/200,
                           &left_pwm, &right_pwm);

    TEST_ASSERT_EQUAL_INT_MESSAGE(0, left_pwm,
        "Left PWM not zero when line-lost active");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, right_pwm,
        "Right PWM not zero when line-lost active");
}

/** Motor commands remain zero for any PID output magnitude while active. */
void test_line_lost_motor_zero_regardless_of_pid_output(void)
{
    LineLostState ll;
    line_lost_init(&ll);
    ll.active = true; /* force active directly for this unit test */

    float test_outputs[] = { -255.0f, -100.0f, 0.0f, 100.0f, 255.0f };
    for (int i = 0; i < 5; ++i) {
        int lp = 1, rp = 1;
        compute_motor_commands(&ll, test_outputs[i], 200, &lp, &rp);
        TEST_ASSERT_EQUAL_INT(0, lp);
        TEST_ASSERT_EQUAL_INT(0, rp);
    }
}

/* =========================================================================
 * (d) PID-LLR-0031 – recovery once a valid sensor reading returns
 * ========================================================================= */

void test_line_lost_clears_on_sensor_recovery(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    /* Trigger line-lost */
    uint32_t t = 0;
    for (uint32_t i = 0; i <= LINE_LOST_TIMEOUT_MS + 10; i += 10) {
        line_lost_update(&ll, true, t + i);
    }
    TEST_ASSERT_TRUE(ll.active);

    /* One sample with a sensor seeing the line */
    line_lost_update(&ll, /*all_dark=*/false, t + LINE_LOST_TIMEOUT_MS + 20);

    TEST_ASSERT_FALSE_MESSAGE(ll.active,
        "line_lost.active not cleared after sensor recovery");
    TEST_ASSERT_FALSE(ll.timer_running);
}

/** After recovery, motor commands should reflect normal PID output again. */
void test_motor_commands_normal_after_recovery(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    /* Trigger then recover */
    uint32_t t = 0;
    for (uint32_t i = 0; i <= LINE_LOST_TIMEOUT_MS + 10; i += 10) {
        line_lost_update(&ll, true, t + i);
    }
    line_lost_update(&ll, false, t + LINE_LOST_TIMEOUT_MS + 20);
    TEST_ASSERT_FALSE(ll.active);

    /* Now motor commands should be non-zero for a non-zero PID output */
    int lp = 0, rp = 0;
    compute_motor_commands(&ll, /*pid_output=*/20.0f, /*base_speed=*/200,
                           &lp, &rp);

    /* left = base - correction = 200 - 20 = 180
     * right = base + correction = 200 + 20 = 220 */
    TEST_ASSERT_EQUAL_INT(180, lp);
    TEST_ASSERT_EQUAL_INT(220, rp);
}

/** After recovery, a fresh all-dark period must wait another full timeout
 *  before line-lost is re-asserted. */
void test_line_lost_requires_full_timeout_after_recovery(void)
{
    LineLostState ll;
    line_lost_init(&ll);

    uint32_t t = 0;

    /* First trigger */
    for (uint32_t i = 0; i <= LINE_LOST_TIMEOUT_MS + 10; i += 10) {
        line_lost_update(&ll, true, t + i);
    }
    TEST_ASSERT_TRUE(ll.active);

    /* Recovery */
    t += LINE_LOST_TIMEOUT_MS + 20;
    line_lost_update(&ll, false, t);
    TEST_ASSERT_FALSE(ll.active);

    /* Partial darkness – less than timeout */
    for (uint32_t i = 10; i < LINE_LOST_TIMEOUT_MS; i += 10) {
        line_lost_update(&ll, true, t + i);
        TEST_ASSERT_FALSE_MESSAGE(ll.active,
            "line_lost re-asserted before full timeout after recovery");
    }
}

/* =========================================================================
 * Additional edge-case: zero ki should not crash (divide-by-zero guard)
 * ========================================================================= */

void test_pid_zero_ki_no_crash(void)
{
    PidState pid;
    pid_init(&pid, 5.4f, 0.0f, 0.35f);
    /* Should not crash or produce NaN */
    float out = pid_update(&pid, 100.0f, 10);
    (void)out;
    TEST_PASS();
}

/* =========================================================================
 * Main
 * ========================================================================= */

int main(void)
{
    UNITY_BEGIN();

    /* (a) Integrator clamp – PID-LLR-0032 */
    RUN_TEST(test_integrator_clamp_positive_error);
    RUN_TEST(test_integrator_clamp_negative_error);
    RUN_TEST(test_integrator_clamp_symmetry);

    /* (b) Line-lost NOT triggered before 300 ms – PID-LLR-0031 */
    RUN_TEST(test_line_lost_not_triggered_before_timeout);
    RUN_TEST(test_line_lost_timer_resets_on_recovery);

    /* (c) Line-lost triggered at/after 300 ms, motor cmd = 0 – PID-LLR-0031 */
    RUN_TEST(test_line_lost_triggered_at_timeout);
    RUN_TEST(test_line_lost_motor_commands_zero_when_active);
    RUN_TEST(test_line_lost_motor_zero_regardless_of_pid_output);

    /* (d) Recovery – PID-LLR-0031 */
    RUN_TEST(test_line_lost_clears_on_sensor_recovery);
    RUN_TEST(test_motor_commands_normal_after_recovery);
    RUN_TEST(test_line_lost_requires_full_timeout_after_recovery);

    /* Edge cases */
    RUN_TEST(test_pid_zero_ki_no_crash);

    return UNITY_END();
}
