#ifndef MOTOR_HAL_HPP
#define MOTOR_HAL_HPP

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "Motor/Motor_config.hpp"

// Motor direction
enum class MotorState {
    STOP,
    CW,   // Clockwise
    CCW   // Counter-Clockwise
};

class MotorHal {
public:
    MotorHal(uint in1, uint in2, uint en);
    void init(); 
    void setMotor(MotorState state, float duty); // duty: 0.0 -> 1.0

private:
    uint _in1, _in2, _en;
    uint _pwmSlice;
};

#endif
