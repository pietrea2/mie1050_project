#pragma once
// slip_detector.h  -  real-time wheel slip detection (no ML, just physics checks)
//
// Two independent checks run every sample (100 Hz). Either one can flag slip:
//
//  1. VELOCITY MISMATCH (what you'd expect):
//     The car's real ground speed is estimated by integrating the IMU's forward
//     acceleration, kept honest by gently pulling it toward the wheel speed
//     whenever the two agree. When the wheel speed and this car-speed estimate
//     disagree by a lot for a few samples, the wheel is slipping:
//       - wheel much SLOWER than the car  -> BRAKING slip (wheel locked, car sliding)
//       - wheel much FASTER than the car  -> TRACTION slip (wheelspin on launch)
//     Slip ratio: braking  s = (v_car - v_wheel) / v_car
//                 traction s = (v_wheel - v_car) / v_wheel
//
//  2. IMPOSSIBLE WHEEL ACCELERATION (axis-independent backup):
//     The wheel speed changes much faster than the IMU says the car body is
//     accelerating. E.g. full throttle then sudden stop: the wheel goes from
//     2 m/s to 0 in ~40 ms (~50 m/s^2 = 5 g) but the body only decelerates at
//     ~0.5 g. Tyres can't do that without sliding. This check uses the
//     horizontal acceleration MAGNITUDE, so it works even before the forward
//     axis is known.
//
// Forward axis: by default the detector learns which IMU axis (+/-X or +/-Y) is
// "forward" by correlating wheel acceleration with IMU acceleration during the
// first few throttle changes (one launch is usually enough). Check 1 is off
// until then; check 2 works from the start. To skip learning, set
// SLIP_FWD_AXIS below (lift the car's nose: the axis that goes POSITIVE is
// forward, with sign +).
//
// Units in: accel in g, gyro in deg/s, speed in m/s, dt in seconds.

#include <stdint.h>

// ---------------------------------------------------------------- configuration
#define SLIP_AXIS_AUTO   0
#define SLIP_AXIS_X_POS  1
#define SLIP_AXIS_X_NEG  2
#define SLIP_AXIS_Y_POS  3
#define SLIP_AXIS_Y_NEG  4
#ifndef SLIP_FWD_AXIS
// Inferred from the Tuesday logs (cleaned_data_tues): X tracks speed*yaw-rate
// in turns (slope ~1.0, r = 0.85-0.97), so X = left and Y = fore/aft; in every
// clear launch/stop the Y accel has the opposite sign to the wheel accel.
// => forward = -Y. Set to SLIP_AXIS_AUTO to learn it on the car instead.
#define SLIP_FWD_AXIS    SLIP_AXIS_Y_NEG
#endif

// Check 1: velocity mismatch
#define SLIP_MIN_SPEED_MPS     0.50f   // ignore slip below this speed (wheel or car)
#define SLIP_V_DIFF_MPS        0.40f   // |v_wheel - v_car| must exceed this ...
#define SLIP_RATIO_THRESH      0.35f   // ... and slip ratio must exceed this
#define SLIP_V_PERSIST         3       // consecutive samples (3 = 30 ms at 100 Hz)

// Check 2: impossible wheel acceleration
#define SLIP_ACC_WHEEL_MIN     8.0f    // |wheel accel| must exceed this (m/s^2, ~0.8 g) ...
#define SLIP_ACC_MARGIN        6.0f    // ... and exceed the IMU's horizontal accel by this (m/s^2)
#define SLIP_ACC_PERSIST       3       // consecutive samples (30 ms)
#define SLIP_ACC_SPAN          4       // wheel accel = speed change over this many samples (40 ms)

// Car-speed estimator
#define SLIP_FUSION_TAU_S      0.3f    // how fast the IMU estimate is pulled to wheel speed when they agree
#define SLIP_BIAS_TAU_S        1.0f    // how fast the forward-accel bias (tilt, calibration error) is learned
#define SLIP_WHEEL_LP_S        0.02f   // wheel-speed smoothing before differentiating (encoder jitter)
#define SLIP_MAX_EVENT_S       1.5f    // a real slip is short; after this, re-sync to wheel speed
#define SLIP_STILL_ACC_MS2     0.6f    // "stationary" = horizontal accel below this ...
#define SLIP_STILL_GYR_DPS     8.0f    // ... and gyro magnitude below this ...
#define SLIP_STILL_TIME_S      0.15f   // ... with the wheel stopped, for this long -> car speed = 0
#define SLIP_WHEEL_ZERO_RESET_S 1.0f   // wheel stopped this long -> car speed = 0 no matter what

// Forward-axis learning
#define SLIP_LEARN_MIN_SAMPLES 40      // informative samples needed (0.4 s of throttle change)
#define SLIP_LEARN_DOMINANCE   2.0f    // winning axis must correlate this many times better
#define SLIP_LEARN_THROTTLE_MIN 1397   // only learn while throttle >= this (not reversing)

// LED indicator
#define SLIP_LED_HOLD_MS       2000UL  // LED stays on this long after the last slip sample

#define SLIP_G 9.80665f

// ---------------------------------------------------------------- API
enum SlipType : uint8_t { SLIP_NONE = 0, SLIP_TRACTION = 1, SLIP_BRAKING = 2 };

enum SlipSource : uint8_t { SLIP_SRC_NONE = 0, SLIP_SRC_VELOCITY = 1, SLIP_SRC_ACCEL = 2, SLIP_SRC_BOTH = 3 };

struct SlipState {
  SlipType   type;          // current slip type (SLIP_NONE when not slipping)
  SlipSource source;        // which check(s) fired
  bool       started;       // true only on the sample a new slip event begins
  bool       ended;         // true only on the sample a slip event ends
  float      v_wheel;       // wheel speed used (m/s)
  float      v_car;         // estimated car ground speed (m/s)
  float      ratio;         // current slip ratio 0..1
  float      a_wheel;       // wheel acceleration (m/s^2)
  float      a_horiz;       // IMU horizontal acceleration magnitude (m/s^2)
  float      a_fwd;         // IMU forward acceleration (m/s^2), bias removed, 0 until axis known
  float      a_bias;        // estimated forward-accel bias (m/s^2)
  float      event_s;       // duration of the current/last event (s)
  float      peak_ratio;    // largest ratio seen in the current/last event
  bool       axis_known;    // forward axis known (fixed or learned)
  bool       axis_just_learned; // true only on the sample the axis was learned
  uint8_t    axis;          // SLIP_AXIS_* in use
};

// Reset all detector state. Call once in setup().
void slipSetup();

// Feed one sample. Call at a steady rate (the 100 Hz classifier tick).
//   ax..az in g, gx..gz in deg/s, wheel speed in m/s,
//   throttle_pw = PWM actually sent to the ESC (us), dt_s = time since last call.
const SlipState& slipUpdate(float ax_g, float ay_g, float az_g,
                            float gx_dps, float gy_dps, float gz_dps,
                            float wheel_speed_mps, int throttle_pw, float dt_s);

const SlipState& slipGetState();
bool  slipIsActive();
float slipGetCarSpeed();
const char* slipTypeName(SlipType t);
const char* slipAxisName(uint8_t axis);

// Pure helper: slip ratio from wheel and car speed (0 = no slip, 1 = locked / pure spin).
float slipRatio(float v_wheel, float v_car);

// LED indicator: on when slip is detected, off SLIP_LED_HOLD_MS after the last slip sample.
void slipIndicatorBegin(int pin);
void slipIndicatorUpdate(bool slip_now, unsigned long now_ms);
