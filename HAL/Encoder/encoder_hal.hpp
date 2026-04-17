#ifndef ENCODER_HAL_HPP
#define ENCODER_HAL_HPP

#include "pico/stdlib.h"
#include "Encoder/encoder_config.hpp"

/* ================================================================
 * Enum: EncoderDirection
 * ================================================================ */
enum class EncoderDirection { UNKNOWN, FORWARD, BACKWARD };

/* ================================================================
 * Class: EncoderHAL
 *
 * FIX: increased static instance registry from 2 → 4
 *      to support 4 encoders simultaneously.
 * ================================================================ */
class EncoderHAL
{
public:
    EncoderHAL(uint pinA, uint pinB);

    void             encoder_init();
    int32_t          encoder_getTicks()     const;
    void             encoder_clear();
    EncoderDirection encoder_getDirection() const;

private:
    static void encoder_gpioCallback(uint gpio, uint32_t events);
    void        handleEncoder();

    uint _pinA, _pinB;
    volatile int32_t          _ticks;
    volatile EncoderDirection _direction;
    volatile bool             _lastA, _lastB;

    /* FIX: was [2] — changed to [4] for 4-encoder support */
    static EncoderHAL* instances[4];
    static int         instanceCount;
};

#endif // ENCODER_HAL_HPP