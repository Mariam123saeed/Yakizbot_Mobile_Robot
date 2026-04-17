#include "Encoder/encoder_hal.hpp"

/* ================================================================
 * Static Members
 * FIX: array size 2 → 4
 * ================================================================ */
EncoderHAL* EncoderHAL::instances[4] = {nullptr, nullptr, nullptr, nullptr};
int         EncoderHAL::instanceCount = 0;

/* ================================================================
 * Constructor
 * ================================================================ */
EncoderHAL::EncoderHAL(uint pinA, uint pinB)
    : _pinA(pinA), _pinB(pinB),
      _ticks(0), _direction(EncoderDirection::UNKNOWN),
      _lastA(false), _lastB(false)
{
    if (instanceCount < 4)          // FIX: was < 2
        instances[instanceCount++] = this;
}

/* ================================================================
 * encoder_init
 * ================================================================ */
void EncoderHAL::encoder_init()
{
    gpio_init(_pinA);
    gpio_init(_pinB);
    gpio_set_dir(_pinA, GPIO_IN);
    gpio_set_dir(_pinB, GPIO_IN);
    gpio_pull_up(_pinA);
    gpio_pull_up(_pinB);

    _lastA = gpio_get(_pinA);
    _lastB = gpio_get(_pinB);

    gpio_set_irq_enabled_with_callback(
        _pinA,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true,
        &EncoderHAL::encoder_gpioCallback
    );
    gpio_set_irq_enabled(
        _pinB,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true
    );
}

/* ================================================================
 * Static ISR — dispatches to correct instance
 * ================================================================ */
void EncoderHAL::encoder_gpioCallback(uint gpio, uint32_t events)
{
    for (int i = 0; i < instanceCount; i++)
    {
        if (gpio == instances[i]->_pinA || gpio == instances[i]->_pinB)
        {
            instances[i]->handleEncoder();
            return;   // only one instance owns this pin
        }
    }
}

/* ================================================================
 * handleEncoder — quadrature decode
 * ================================================================ */
void EncoderHAL::handleEncoder()
{
    bool a = gpio_get(_pinA);
    bool b = gpio_get(_pinB);

    if (a != _lastA || b != _lastB)
    {
        if (_lastA == _lastB)
        {
            if (a != b) { _ticks++; _direction = EncoderDirection::FORWARD;  }
            else        { _ticks--; _direction = EncoderDirection::BACKWARD; }
        }
        else
        {
            if (a == b) { _ticks++; _direction = EncoderDirection::FORWARD;  }
            else        { _ticks--; _direction = EncoderDirection::BACKWARD; }
        }
    }
    _lastA = a;
    _lastB = b;
}

/* ================================================================
 * Getters
 * ================================================================ */
int32_t          EncoderHAL::encoder_getTicks()     const { return _ticks;     }
EncoderDirection EncoderHAL::encoder_getDirection() const { return _direction; }
void             EncoderHAL::encoder_clear()
{
    _ticks     = 0;
    _direction = EncoderDirection::UNKNOWN;
}