#ifndef MOTOR_HPP
#define MOTOR_HPP

#include "Motor/Motor_hal.hpp"

class Motor {
public:
    Motor(MotorHal& driver);
    void init();                 
    void setSpeed(float speed);  // -1.0 -> +1.0
    void stop();

private:
    MotorHal& _driver;
};

#endif
