#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

// Hardware-agnostic PID controller.
//
// Pure C++ / float math only -- no Arduino.h dependency, so this header
// (and its .cpp) build with a host-native toolchain for unit testing,
// and can be reused unchanged if the sensor array changes (3-IR vs 5-IR)
// or the target MCU changes.
class PIDController {
public:
    PIDController(float kp, float ki, float kd, float integralMin, float integralMax);

    // Computes the PID output for one control-loop tick.
    //   error      = setpoint - measured
    //   integral  += error * dt, clamped to [integralMin_, integralMax_]
    //   derivative = (error - prevError_) / dt, forced to 0 on the first
    //                call after construction or after reset()
    //   output     = kp_*error + ki_*integral_ + kd_*derivative
    float compute(float setpoint, float measured, float dt);

    // Zeroes the integral accumulator and previous error, and re-arms the
    // "first run" flag so the next compute() call has zero derivative.
    void reset();

private:
    float kp_, ki_, kd_;
    float integralMin_, integralMax_;
    float integral_;
    float prevError_;
    bool firstRun_;
};

#endif // PID_CONTROLLER_H
