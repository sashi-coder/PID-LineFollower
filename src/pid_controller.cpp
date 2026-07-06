/**
 * @file pid_controller.cpp
 * @brief PID controller and line-lost safety logic implementation.
 *
 * No Arduino.h dependency – pure portable C++ so the logic can be
 * unit-tested on a native host.
 *
 * Requirements implemented:
 *   PID-LLR-0031 – line-lost detection and motor-stop enforcement
 *   PID-LLR-0032 – PID integrator anti-windup clamp
 */

#include "pid_controller.h"

/* -------------------------------------------------------------------------
 * Helpers
 * ---------------------------------------------------------------------- */

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int clampi(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* -------------------------------------------------------------------------
 * PID
 * ---------------------------------------------------------------------- */

void pid_init(PidState *pid, float kp, float ki, float kd)
{
    pid->kp         = kp;
    pid->ki         = ki;
    pid->kd         = kd;
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

float pid_update(PidState *pid, float error, uint32_t dt_ms)
{
    if (dt_ms == 0) dt_ms = 1;          /* guard against divide-by-zero */

    float dt_s = (float)dt_ms / 1000.0f;

    /* Proportional */
    float p_term = pid->kp * error;

    /* Integral accumulation */
    pid->integral += error * dt_s;

    /* --- PID-LLR-0032: clamp the integrator so its contribution to the
     *     final PWM output cannot exceed +/-INTEGRATOR_CLAMP counts.
     *     The raw integral is bounded to +/-(INTEGRATOR_CLAMP / ki) so
     *     that (ki * integral) stays within the window.  When ki == 0 the
     *     clamp is skipped to avoid a divide-by-zero.                    */
    if (pid->ki != 0.0f) {
        float integral_limit = INTEGRATOR_CLAMP / pid->ki; // PID-LLR-0032
        pid->integral = clampf(pid->integral, -integral_limit, integral_limit);
    }

    float i_term = pid->ki * pid->integral;

    /* Derivative */
    float d_term = pid->kd * (error - pid->prev_error) / dt_s;
    pid->prev_error = error;

    return p_term + i_term + d_term;
}

void pid_reset(PidState *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

/* -------------------------------------------------------------------------
 * Line-lost state machine
 * ---------------------------------------------------------------------- */

void line_lost_init(LineLostState *ll)
{
    ll->active          = false;
    ll->no_line_since_ms = 0;
    ll->timer_running   = false;
}

void line_lost_update(LineLostState *ll, bool all_sensors_dark, uint32_t now_ms)
{
    /* PID-LLR-0031: detect continuous all-dark for >= LINE_LOST_TIMEOUT_MS */
    if (!all_sensors_dark) {
        /* At least one sensor sees the line – cancel timer and clear flag */
        ll->timer_running    = false;
        ll->no_line_since_ms = 0;
        ll->active           = false;   // PID-LLR-0031: recovery path
        return;
    }

    /* All sensors dark */
    if (!ll->timer_running) {
        /* First dark sample – start the debounce timer */
        ll->no_line_since_ms = now_ms;
        ll->timer_running    = true;
    }

    /* Check whether the timeout has elapsed */
    uint32_t elapsed = now_ms - ll->no_line_since_ms;
    if (elapsed >= LINE_LOST_TIMEOUT_MS) {
        ll->active = true;              // PID-LLR-0031: assert line-lost
    }
}

/* -------------------------------------------------------------------------
 * Motor command computation with line-lost override
 * ---------------------------------------------------------------------- */

void compute_motor_commands(const LineLostState *ll,
                            float pid_output,
                            int   base_speed,
                            int  *left_pwm,
                            int  *right_pwm)
{
    /* PID-LLR-0031: while line-lost is active, force both motors to zero.
     * This is the ONLY place motor PWM values are produced; no other code
     * path can override this because compute_motor_commands() is the sole
     * function that writes *left_pwm / *right_pwm, and the caller in
     * main.cpp passes these values directly to forward().               */
    if (ll->active) {                   // PID-LLR-0031
        *left_pwm  = 0;
        *right_pwm = 0;
        return;
    }

    /* Normal PID-driven output */
    int correction = (int)pid_output;
    *left_pwm  = clampi(base_speed - correction, -255, 255);
    *right_pwm = clampi(base_speed + correction, -255, 255);
}
