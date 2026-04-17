#include "Motor/Motor.hpp"

// Constructor
Motor::Motor(MotorHal& driver)
    : _driver(driver) {}

// Initialize motor hardware
void Motor::init() {
    _driver.init();
}

// Set motor speed with direction
void Motor::setSpeed(float speed) {
    // MAXIMUM SPEED (80%)
    const float MAX_SPEED = 0.8f;
    
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed < -MAX_SPEED) speed = -MAX_SPEED;
    
    if (speed > 0) {
        _driver.setMotor(MotorState::CW, speed);
    } else if (speed < 0) {
        _driver.setMotor(MotorState::CCW, -speed);
    } else {
        stop();
    }
}

// Stop the motor
void Motor::stop() {
    _driver.setMotor(MotorState::STOP, 0);
}
