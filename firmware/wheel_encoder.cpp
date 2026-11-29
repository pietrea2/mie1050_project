#include "wheel_encoder.h"

// Shared between the ISR and the main code, so they must be volatile.
static volatile uint32_t pulseCount = 0;
static volatile uint32_t lastPulseUs = 0;

// Spinlock so reads/writes of the counter from loop() are atomic w.r.t. the ISR.
static portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// State for RPM calculation
static uint32_t rpmLastCount = 0;
static uint32_t rpmLastMs = 0;

void wheelEncoderSetup() {
    // The module drives OUT itself, so plain INPUT is enough.
    // (If your module has an open-collector output, switch to INPUT_PULLUP.)
    pinMode(WHEEL_ENCODER_PIN, INPUT);

    pulseCount = 0;
    lastPulseUs = micros();
    rpmLastCount = 0;
    rpmLastMs = millis();

    // RISING = fires when OUT goes LOW -> HIGH (each slot passing the beam).
    attachInterrupt(digitalPinToInterrupt(WHEEL_ENCODER_PIN), wheelEncoderISR, RISING);
}

void IRAM_ATTR wheelEncoderISR() {
    uint32_t now = micros();

    portENTER_CRITICAL_ISR(&encoderMux);
    if (now - lastPulseUs >= WHEEL_ENCODER_DEBOUNCE_US) {
        pulseCount++;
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
    portEXIT_CRITICAL(&encoderMux);
    rpmLastCount = 0;
    rpmLastMs = millis();
}

float wheelEncoderGetRevolutions() {
    return (float)wheelEncoderGetCount() / WHEEL_ENCODER_SLOTS;
}

float wheelEncoderGetDistance() {
    return wheelEncoderGetRevolutions() * PI * CAR_WHEEL_DIAMETER_M;
}

float wheelEncoderGetRPM() {
    uint32_t nowMs = millis();
    uint32_t count = wheelEncoderGetCount();

    uint32_t dtMs = nowMs - rpmLastMs;
    if (dtMs == 0) {
        return 0.0f;
    }

    uint32_t pulses = count - rpmLastCount;
    rpmLastCount = count;
    rpmLastMs = nowMs;

    // pulses per ms -> revolutions per minute
    return (pulses * 60000.0f) / (WHEEL_ENCODER_SLOTS * (float)dtMs);
}

float wheelEncoderRPMToSpeed(float rpm) {
    // revolutions/min * circumference (m/rev) / 60 (s/min) = m/s
    return rpm * PI * CAR_WHEEL_DIAMETER_M / 60.0f;
}