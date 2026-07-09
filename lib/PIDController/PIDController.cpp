#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd, float integralMin, float integralMax)
    : kp_(kp), ki_(ki), kd_(kd),
      integralMin_(integralMin), integralMax_(integralMax),
      integral_(0.0f), prevError_(0.0f), firstRun_(true) {
}

float PIDController::compute(float setpoint, float measured, float dt) {
    float error = setpoint - measured;

    integral_ += error * dt;
    if (integral_ > integralMax_) integral_ = integralMax_;
    if (integral_ < integralMin_) integral_ = integralMin_;

    float derivative = 0.0f;
    if (!firstRun_ && dt > 0.0f) {
        derivative = (error - prevError_) / dt;
    }
    firstRun_ = false;

    prevError_ = error;

    return kp_ * error + ki_ * integral_ + kd_ * derivative;
}

void PIDController::reset() {
    integral_ = 0.0f;
    prevError_ = 0.0f;
    firstRun_ = true;
}
