#include "PID/PID.hpp"

/* ============================================================
 * Constructor
 * Note: member initialisation order must match declaration order.
 * kp_ / ki_ / kd_ are now taken from the CORRECTED struct fields.
 * ============================================================ */
MotorPID::MotorPID(PIDINPUT* PIDIn)
    : target_RPM_(PIDIn->expected_speed),
      clock_wise_(true),
      throttle_(0.0f),
      dt_(PIDIn->dt),
      kp_(PIDIn->kp),
      ki_(PIDIn->ki),   // ← was incorrectly mapped to kd field before
      kd_(PIDIn->kd),   // ← was incorrectly mapped to ki field before
      error_(0.0f),
      last_error_(0.0f),
      error_sum_(0.0f)
{
    if (ki_ != 0.0f)
    {
        integral_max_ =  MAX_RPM / ki_;
        integral_min_ = -MAX_RPM / ki_;
    }
    else
    {
        integral_max_ = 0.0f;
        integral_min_ = 0.0f;
    }
}

/* ============================================================
 * SetSpeedRPM
 * ============================================================ */
void MotorPID::SetSpeedRPM(float rpm, bool cw)
{
    target_RPM_ = cw ? rpm : -rpm;
    clock_wise_ = cw;
    throttle_   = clamp(target_RPM_ / MAX_RPM, -1.0f, 1.0f);
    error_sum_  = 0.0f;   // reset integrator on target change
    last_error_ = 0.0f;
}

/* ============================================================
 * ComputePID
 * ============================================================ */
MotorPID::PIDOUTPUT MotorPID::ComputePID(float motor_speed)
{
    PIDOUTPUT out;

    error_ = target_RPM_ - motor_speed;

    // Integral with anti-windup
    error_sum_ += error_ * dt_;
    error_sum_  = clamp(error_sum_, integral_min_, integral_max_);

    out.p = kp_ * error_;
    out.i = ki_ * error_sum_;
    out.d = (dt_ > 0.0f) ? kd_ * ((error_ - last_error_) / dt_) : 0.0f;

    out.total  = out.p + out.i + out.d;
    last_error_ = error_;

    return out;
}

/* ============================================================
 * UpdateThrottle
 * ============================================================ */
float MotorPID::UpdateThrottle(float motor_speed)
{
    float delta   = ComputePID(motor_speed).total / MAX_RPM;
    float t       = clamp(throttle_ + delta, -1.0f, 1.0f);
    throttle_     = t;
    return t;
}

/* ============================================================
 * clamp
 * ============================================================ */
float MotorPID::clamp(float value, float min, float max)
{
    return (value > max) ? max : (value < min) ? min : value;
}

/* ============================================================
 * Destructor
 * ============================================================ */
MotorPID::~MotorPID() {}