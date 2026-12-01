#include "wheel_encoder.h"

// Shared between the ISR and the main code, so they must be volatile.
static volatile uint32_t pulseCount = 0;
static volatile uint32_t lastPulseUs = 0;
static volatile uint32_t pulsePeriodUs = 0;

// Spinlock so reads/writes of the counter from loop() are atomic w.r.t. the ISR.
static portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

void wheelEncoderSetup() {
    // The module drives OUT itself, so plain INPUT is enough.
    // (If your module has an open-collector output, switch to INPUT_PULLUP.)
    pinMode(WHEEL_ENCODER_PIN, INPUT);

    portENTER_CRITICAL(&encoderMux);
    pulseCount = 0;
    lastPulseUs = 0;
    pulsePeriodUs = 0;
    portEXIT_CRITICAL(&encoderMux);
    // RISING = fires when OUT goes LOW -> HIGH (each slot passing the beam).
    attachInterrupt(digitalPinToInterrupt(WHEEL_ENCODER_PIN), wheelEncoderISR, RISING);
}

void IRAM_ATTR wheelEncoderISR() {
    uint32_t now = micros();

    portENTER_CRITICAL_ISR(&encoderMux);
    if (lastPulseUs == 0 || now - lastPulseUs >= WHEEL_ENCODER_DEBOUNCE_US) {
        pulseCount++;
        if (lastPulseUs != 0) {
            pulsePeriodUs = now - lastPulseUs;
        }
        lastPulseUs = now;
    }
    portEXIT_CRITICAL_ISR(&encoderMux);
}

uint32_t wheelEncoderGetCount() {
    portENTER_CRITICAL(&encoderMux);
    uint32_t count = pulseCount;
    portEXIT_CRITICAL(&encoderMux);
    return count;
}

void wheelEncoderReset() {
    portENTER_CRITICAL(&encoderMux);
    pulseCount = 0;
    lastPulseUs = 0;
    pulsePeriodUs = 0;
    portEXIT_CRITICAL(&encoderMux);
}

float wheelEncoderGetRevolutions() {
    return (float)wheelEncoderGetCount() / WHEEL_ENCODER_SLOTS;
}

float wheelEncoderGetDistance() {
    return wheelEncoderGetRevolutions() * PI * CAR_WHEEL_DIAMETER_M;
}

float wheelEncoderGetRPM() {
    // Snapshot pulse timing atomically. This period-based estimate can be
    // refreshed frequently without the coarse quantization of a short
    // fixed-window pulse count.
    uint32_t lastPulse;
    uint32_t period;
    portENTER_CRITICAL(&encoderMux);
    lastPulse = lastPulseUs;
    period = pulsePeriodUs;
    portEXIT_CRITICAL(&encoderMux);

    if (lastPulse == 0 || period == 0) {
        return 0.0f; // Fewer than two encoder pulses have been observed.
    }

    uint32_t nowUs = micros();
    uint32_t ageUs = nowUs - lastPulse;

    // Declare the wheel stopped if no new pulse arrives for several expected
    // pulse periods. A 30 ms floor avoids an overly long stale-speed hold at
    // higher speeds while still allowing slower encoder pulse intervals.
    uint32_t timeoutUs = period * 3;
    if (timeoutUs < 30000UL) timeoutUs = 30000UL;
    if (ageUs > timeoutUs) {
        return 0.0f;
    }

    return 60000000.0f / (WHEEL_ENCODER_SLOTS * (float)period);
}

float wheelEncoderRPMToSpeed(float rpm) {
    // revolutions/min * circumference (m/rev) / 60 (s/min) = m/s
    return rpm * PI * CAR_WHEEL_DIAMETER_M / 60.0f;
}