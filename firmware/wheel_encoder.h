#ifndef WHEEL_ENCODER_H
#define WHEEL_ENCODER_H

#include <Arduino.h>

// Pin the sensor OUT is connected to (Arduino pin numbering, the IDE default)
#define WHEEL_ENCODER_PIN        D7

// Number of slots on the encoder disc (20 for the common TT-motor disc)
#define WHEEL_ENCODER_SLOTS      20

// Ignore edges closer together than this (microseconds). Guards against
// electrical noise from motors. 20 slots @ 3000 RPM = 1 ms per slot, so
// 200 us is well below any real pulse spacing.
#define WHEEL_ENCODER_DEBOUNCE_US 200

// Wheel diameter in metres, used for distance/speed helpers. Set to your wheel.
#define ENCODER_WHEEL_DIAMETER_M         0.026f
#define CAR_WHEEL_DIAMETER_M             0.065f

// Configure the pin and attach the interrupt. Call once in setup().
void wheelEncoderSetup();

// ISR: runs on every RISING edge (OUT goes HIGH = slot passes the beam).
void wheelEncoderISR();

// Total pulses counted since setup (or since the last reset).
uint32_t wheelEncoderGetCount();

// Reset the pulse count to zero.
void wheelEncoderReset();

// Wheel revolutions since setup/reset.
float wheelEncoderGetRevolutions();

// Distance travelled by the wheel in metres since setup/reset.
float wheelEncoderGetDistance();

// Wheel speed in RPM, computed from pulses since the last call to this
// function. Call it periodically (e.g. every 100 ms) from loop().
float wheelEncoderGetRPM();

// Convert a wheel RPM (from wheelEncoderGetRPM) into car speed in m/s,
// using CAR_WHEEL_DIAMETER_M. Speed only - a single encoder can't tell
// forward from reverse. This does not take a new measurement, so it doesn't
// disturb the RPM window; pass it the RPM you already have.
float wheelEncoderRPMToSpeed(float rpm);

#endif // WHEEL_ENCODER_H