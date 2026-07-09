// Host-native unit tests for PIDController.
//
// Build & run (no Arduino/AVR toolchain required):
//   g++ -std=c++14 -Ilib/PIDController test/native/test_pid_controller.cpp \
//       lib/PIDController/PIDController.cpp -o /tmp/test_pid_controller && \
//       /tmp/test_pid_controller

#include "PIDController.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

static int g_failures = 0;

static bool nearlyEqual(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (!(cond)) {                                                      \
            std::printf("FAIL: %s (line %d)\n", msg, __LINE__);             \
            g_failures++;                                                   \
        } else {                                                            \
            std::printf("PASS: %s\n", msg);                                 \
        }                                                                    \
    } while (0)

// Proportional-only: no I/D contribution, output == kp * error, and the
// very first call must not apply any derivative kick.
static void test_proportional_only_and_first_call_no_derivative() {
    PIDController pid(2.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    float out = pid.compute(/*setpoint=*/10.0f, /*measured=*/4.0f, /*dt=*/0.1f);
    // error = 6, derivative forced to 0 on first call, integral = 6*0.1=0.6
    // but ki=0 so it doesn't show up in output.
    CHECK(nearlyEqual(out, 12.0f), "proportional-only output equals kp*error");
}

// Integral accumulates error*dt across calls (ki-only gain).
static void test_integral_accumulation() {
    PIDController pid(0.0f, 1.0f, 0.0f, -1000.0f, 1000.0f);
    float out1 = pid.compute(5.0f, 0.0f, 1.0f); // error=5, integral=5
    float out2 = pid.compute(5.0f, 0.0f, 1.0f); // error=5, integral=10
    CHECK(nearlyEqual(out1, 5.0f), "integral after first call equals error*dt");
    CHECK(nearlyEqual(out2, 10.0f), "integral accumulates across calls");
}

// Integral clamps to the configured [integralMin, integralMax] window
// (anti-windup).
static void test_integral_anti_windup_clamp() {
    PIDController pid(0.0f, 1.0f, 0.0f, -2.0f, 2.0f);
    // Each call adds error*dt = 10*1 = 10, which would run away without
    // clamping.
    float out1 = pid.compute(10.0f, 0.0f, 1.0f);
    float out2 = pid.compute(10.0f, 0.0f, 1.0f);
    float out3 = pid.compute(10.0f, 0.0f, 1.0f);
    CHECK(nearlyEqual(out1, 2.0f), "integral clamps to integralMax on first overflow");
    CHECK(nearlyEqual(out2, 2.0f), "integral stays clamped at integralMax");
    CHECK(nearlyEqual(out3, 2.0f), "integral remains clamped across further calls");

    // Drive error negative to verify the lower clamp too.
    PIDController pid2(0.0f, 1.0f, 0.0f, -2.0f, 2.0f);
    pid2.compute(-10.0f, 0.0f, 1.0f);
    pid2.compute(-10.0f, 0.0f, 1.0f);
    float outNeg = pid2.compute(-10.0f, 0.0f, 1.0f);
    CHECK(nearlyEqual(outNeg, -2.0f), "integral clamps to integralMin");
}

// Derivative term must be exactly 0 on the very first compute() call after
// construction (no derivative kick from an undefined prevError_), even
// with a nonzero error.
static void test_derivative_zero_on_first_call() {
    PIDController pid(0.0f, 0.0f, 5.0f, -100.0f, 100.0f);
    float out = pid.compute(100.0f, 0.0f, 0.5f); // error = 100, huge if derivative used
    CHECK(nearlyEqual(out, 0.0f), "derivative contributes 0 on first compute() call");
}

// Derivative term reflects (error - prevError_) / dt on subsequent calls.
static void test_derivative_after_first_call() {
    PIDController pid(0.0f, 0.0f, 1.0f, -100.0f, 100.0f);
    pid.compute(5.0f, 0.0f, 1.0f);   // error = 5, derivative forced 0
    float out = pid.compute(8.0f, 0.0f, 1.0f); // error = 8, derivative = (8-5)/1 = 3
    CHECK(nearlyEqual(out, 3.0f), "derivative computed from error delta on 2nd call");
}

// reset() zeroes integral and prevError_, and re-arms first-run so the
// next compute() call again has zero derivative.
static void test_reset_reinitializes_state() {
    PIDController pid(0.0f, 1.0f, 1.0f, -100.0f, 100.0f);
    pid.compute(5.0f, 0.0f, 1.0f);  // integral=5, prevError=5, firstRun cleared
    pid.compute(5.0f, 0.0f, 1.0f);  // integral=10, prevError=5, derivative=0

    pid.reset();

    // Immediately after reset, a call with a big error must show zero
    // derivative and integral must have restarted from 0.
    float out = pid.compute(100.0f, 0.0f, 1.0f); // error=100
    // ki*integral = 1*(100*1)=100 (integral restarted from 0, this call's own
    // contribution), kd*derivative = 0 (first call after reset).
    CHECK(nearlyEqual(out, 100.0f),
          "reset() clears integral/prevError and re-arms first-run flag");
}

// error = setpoint - measured (not the other way around).
static void test_error_sign_convention() {
    PIDController pid(1.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    float out = pid.compute(/*setpoint=*/3.0f, /*measured=*/10.0f, /*dt=*/1.0f);
    CHECK(nearlyEqual(out, -7.0f), "error is setpoint - measured");
}

int main() {
    test_proportional_only_and_first_call_no_derivative();
    test_integral_accumulation();
    test_integral_anti_windup_clamp();
    test_derivative_zero_on_first_call();
    test_derivative_after_first_call();
    test_reset_reinitializes_state();
    test_error_sign_convention();

    if (g_failures == 0) {
        std::printf("\nAll PIDController tests passed.\n");
        return 0;
    }
    std::printf("\n%d PIDController test(s) FAILED.\n", g_failures);
    return 1;
}
