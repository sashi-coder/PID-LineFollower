/**
 * @file main.cpp
 * @brief PID Line Follower – main Arduino sketch.
 *
 * Safety requirements implemented (via pid_controller.h / pid_controller.cpp):
 *   PID-LLR-0031 – line-lost detection and motor-stop enforcement
 *   PID-LLR-0032 – PID integrator anti-windup clamp
 *
 * Original author: vilas
 */

#include <Arduino.h>
#include "pid_controller.h"

/* -------------------------------------------------------------------------
 * Pin assignments
 * ---------------------------------------------------------------------- */

// Motor driver direction pins
#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

// Motor driver PWM enable pins
#define ENA 6
#define ENB 5

// Encoder pins
#define RIGHTC1 3   // interrupt – swapped to give positive count for forward
#define RIGHTC2 11
#define LEFTC1  2   // interrupt
#define LEFTC2  10

// IR sensor pins (digital; HIGH = line detected, LOW = no line)
#define CENTER_IR 4
#define LEFT_IR   8
#define RIGHT_IR  7

/* -------------------------------------------------------------------------
 * PID tuning
 * ---------------------------------------------------------------------- */

static const float KP = 5.4f;
static const float KI = 0.5f;
static const float KD = 0.35f;

static const int BASE_SPEED = 200;  // nominal forward PWM

/* -------------------------------------------------------------------------
 * Module state (static – no heap allocation)
 * ---------------------------------------------------------------------- */

static PidState      g_pid;
static LineLostState g_line_lost;

static volatile long g_count_left  = 0;
static volatile long g_count_right = 0;

static uint32_t g_last_loop_ms = 0;

/* -------------------------------------------------------------------------
 * Motor driver
 * ---------------------------------------------------------------------- */

/**
 * Drive both motors.
 * Positive values = forward; negative values = reverse.
 * PWM magnitude is clamped to [0, 255] by the hardware write.
 */
static void motor_set(int right_speed, int left_speed)
{
    right_speed = constrain(right_speed, -255, 255);
    left_speed  = constrain(left_speed,  -255, 255);

    if (left_speed >= 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    } else {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
        left_speed = -left_speed;
    }

    if (right_speed >= 0) {
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
    } else {
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
        right_speed = -right_speed;
    }

    analogWrite(ENA, (uint8_t)left_speed);
    analogWrite(ENB, (uint8_t)right_speed);
}

/* -------------------------------------------------------------------------
 * Encoder ISRs
 * ---------------------------------------------------------------------- */

static void isr_counter_left()
{
    if (digitalRead(LEFTC2) > 0) g_count_left++;
    else                          g_count_left--;
}

static void isr_counter_right()
{
    if (digitalRead(RIGHTC2) > 0) g_count_right--;
    else                           g_count_right++;
}

/* -------------------------------------------------------------------------
 * Arduino entry points
 * ---------------------------------------------------------------------- */

void setup()
{
    // Motor outputs
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    // Encoder inputs
    pinMode(RIGHTC1, INPUT_PULLUP);
    pinMode(RIGHTC2, INPUT_PULLUP);
    pinMode(LEFTC1,  INPUT_PULLUP);
    pinMode(LEFTC2,  INPUT_PULLUP);

    // IR sensor inputs
    pinMode(CENTER_IR, INPUT);
    pinMode(LEFT_IR,   INPUT);
    pinMode(RIGHT_IR,  INPUT);

    attachInterrupt(digitalPinToInterrupt(LEFTC1),  isr_counter_left,  RISING);
    attachInterrupt(digitalPinToInterrupt(RIGHTC1), isr_counter_right, RISING);

    Serial.begin(9600);

    // Initialise safety and PID modules
    pid_init(&g_pid, KP, KI, KD);
    line_lost_init(&g_line_lost);

    motor_set(0, 0);
    g_last_loop_ms = millis();
}

void loop()
{
    uint32_t now_ms = millis();
    uint32_t dt_ms  = now_ms - g_last_loop_ms;

    // Run control loop at ~10 ms intervals
    if (dt_ms < 10) return;
    g_last_loop_ms = now_ms;

    /* ---- Read sensors ------------------------------------------------- */
    int s_center = digitalRead(CENTER_IR);
    int s_left   = digitalRead(LEFT_IR);
    int s_right  = digitalRead(RIGHT_IR);

    // All sensors dark = no line under any sensor
    bool all_dark = (!s_center && !s_left && !s_right);

    /* ---- PID-LLR-0031: update line-lost state machine ----------------- */
    line_lost_update(&g_line_lost, all_dark, now_ms); // PID-LLR-0031

    /* ---- If line-lost is active, reset integrator to prevent windup
     *      on re-acquisition, then let compute_motor_commands() enforce
     *      the zero-PWM stop.                                            */
    if (g_line_lost.active) {                          // PID-LLR-0031
        pid_reset(&g_pid);
    }

    /* ---- Compute PID error from sensor positions ---------------------- */
    // Error convention: negative = line to the left, positive = line to right
    float error = 0.0f;
    if (s_left  && !s_right) error = -1.0f;
    if (s_right && !s_left)  error =  1.0f;
    if (s_left  &&  s_right) error =  0.0f;  // both: centred (junction)

    /* ---- PID update (integrator clamp applied inside) ----------------- */
    float pid_out = pid_update(&g_pid, error, dt_ms); // PID-LLR-0032 inside

    /* ---- Compute final motor commands with line-lost override ---------- */
    int left_pwm  = 0;
    int right_pwm = 0;
    compute_motor_commands(&g_line_lost, pid_out, BASE_SPEED,
                           &left_pwm, &right_pwm);    // PID-LLR-0031

    /* ---- Drive motors ------------------------------------------------- */
    motor_set(right_pwm, left_pwm);

    /* ---- Diagnostics -------------------------------------------------- */
    Serial.print("err:");   Serial.print(error);
    Serial.print(" pid:");  Serial.print(pid_out);
    Serial.print(" L:");    Serial.print(left_pwm);
    Serial.print(" R:");    Serial.print(right_pwm);
    Serial.print(" lost:"); Serial.print(g_line_lost.active ? 1 : 0);
    Serial.println();
}
