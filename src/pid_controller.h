/**
 * @file pid_controller.h
 * @brief PID controller and line-lost safety logic for PID Line Follower.
 *
 * This header is intentionally free of Arduino.h so that the logic can be
 * compiled and unit-tested in a native (host) environment.
 *
 * Requirements implemented here:
 *   PID-LLR-0031 – line-lost detection and motor-stop enforcement
 *   PID-LLR-0032 – PID integrator anti-windup clamp
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Compile-time tunables
 * ---------------------------------------------------------------------- */

/** Duration (ms) of continuous all-sensors-dark before line-lost fires.
 *  PID-LLR-0031: default 300 ms. */
#define LINE_LOST_TIMEOUT_MS  300UL

/** Maximum integrator contribution to the final motor command (PWM counts).
 *  PID-LLR-0032: clamp to +/-50. */
#define INTEGRATOR_CLAMP  50.0f

/* -------------------------------------------------------------------------
 * PID state
 * ---------------------------------------------------------------------- */

typedef struct {
    float kp;           /**< Proportional gain */
    float ki;           /**< Integral gain     */
    float kd;           /**< Derivative gain   */
    float integral;     /**< Accumulated integral term (raw, pre-gain) */
    float prev_error;   /**< Error from previous call, for derivative */
} PidState;

/** Initialise a PidState to zero with the given gains. */
void pid_init(PidState *pid, float kp, float ki, float kd);

/**
 * @brief Compute one PID step and return the output PWM correction.
 *
 * The integrator is clamped so that (ki * integral) never exceeds
 * +/-INTEGRATOR_CLAMP PWM counts.  // PID-LLR-0032
 *
 * @param pid    Pointer to persistent PID state.
 * @param error  Current error (setpoint – measurement).
 * @param dt_ms  Time elapsed since last call, in milliseconds (must be > 0).
 * @return       Signed PWM correction value.
 */
float pid_update(PidState *pid, float error, uint32_t dt_ms);

/** Reset integrator and derivative history (e.g. after a line-lost event). */
void pid_reset(PidState *pid);

/* -------------------------------------------------------------------------
 * Line-lost safety state
 * ---------------------------------------------------------------------- */

typedef struct {
    bool     active;            /**< true while line-lost is asserted */
    uint32_t no_line_since_ms;  /**< millis() timestamp when sensors first went dark */
    bool     timer_running;     /**< true while the debounce timer is counting */
} LineLostState;

/** Initialise a LineLostState (not active, timer not running). */
void line_lost_init(LineLostState *ll);

/**
 * @brief Update line-lost state machine; call once per control loop.
 *
 * Implements PID-LLR-0031:
 *   - Starts a timer when all_sensors_dark first becomes true.
 *   - Asserts active after LINE_LOST_TIMEOUT_MS of continuous darkness.
 *   - Clears active (and resets the timer) as soon as any sensor sees a line.
 *
 * @param ll               Pointer to persistent line-lost state.
 * @param all_sensors_dark true when every IR channel reads the no-line level.
 * @param now_ms           Current millis() timestamp.
 */
void line_lost_update(LineLostState *ll, bool all_sensors_dark, uint32_t now_ms);

/**
 * @brief Compute the final motor PWM commands, enforcing the line-lost stop.
 *
 * If ll->active is true the function writes 0 to both outputs regardless of
 * the PID correction supplied.  // PID-LLR-0031
 *
 * @param ll          Pointer to line-lost state (read-only here).
 * @param pid_output  Signed PID correction from pid_update().
 * @param base_speed  Nominal forward speed (PWM counts).
 * @param[out] left_pwm   Resulting left-motor PWM  (-255 … 255).
 * @param[out] right_pwm  Resulting right-motor PWM (-255 … 255).
 */
void compute_motor_commands(const LineLostState *ll,
                            float pid_output,
                            int   base_speed,
                            int  *left_pwm,
                            int  *right_pwm);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */
