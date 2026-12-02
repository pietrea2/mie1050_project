#include "slip_detector.h"
#include <math.h>

#ifdef ARDUINO
  #include <Arduino.h>
#endif

// ---------------------------------------------------------------- state
static SlipState st;

// wheel-speed history for the acceleration check
static float wheel_hist[SLIP_ACC_SPAN + 1];
static float dt_hist[SLIP_ACC_SPAN + 1];
static int   hist_head = 0, hist_count = 0;

static float ax_f = 0, ay_f = 0;        // low-passed horizontal accel (g)
static float a_wheel_f = 0;             // low-passed wheel accel (m/s^2)
static float v_wheel_f = 0;             // smoothed wheel speed (m/s), only for the derivative
static float a_bias = 0;                // forward-accel bias estimate (m/s^2)

static float v_imu = 0;                 // car-speed estimate (m/s)
static float still_s = 0;               // time the car has looked stationary
static float wheel_zero_s = 0;          // time the wheel has read zero
static float suspicious_s = 0;          // time the velocity check has disagreed

static int   v_count = 0, acc_count = 0;   // persistence counters
static SlipType acc_type = SLIP_NONE;

// forward-axis learning
static uint8_t axis = SLIP_FWD_AXIS;
static float   learn_sx = 0, learn_sy = 0;
static int     learn_n = 0;

// LED
static int           led_pin = -1;
static bool          led_on = false;
static unsigned long led_last_slip_ms = 0;

// ---------------------------------------------------------------- helpers
float slipRatio(float v_wheel, float v_car) {
  float ref = fmaxf(v_wheel, v_car);
  if (ref < 1e-3f) return 0.0f;
  return fabsf(v_wheel - v_car) / ref;   // braking: (vc-vw)/vc, traction: (vw-vc)/vw
}

const char* slipTypeName(SlipType t) {
  switch (t) {
    case SLIP_TRACTION: return "TRACTION (wheelspin)";
    case SLIP_BRAKING:  return "BRAKING (wheel lock / slide)";
    default:            return "none";
  }
}

const char* slipAxisName(uint8_t a) {
  switch (a) {
    case SLIP_AXIS_X_POS: return "+X";
    case SLIP_AXIS_X_NEG: return "-X";
    case SLIP_AXIS_Y_POS: return "+Y";
    case SLIP_AXIS_Y_NEG: return "-Y";
    default:              return "unknown";
  }
}

static float forward_accel_g(float ax, float ay) {
  switch (axis) {
    case SLIP_AXIS_X_POS: return  ax;
    case SLIP_AXIS_X_NEG: return -ax;
    case SLIP_AXIS_Y_POS: return  ay;
    case SLIP_AXIS_Y_NEG: return -ay;
    default:              return 0.0f;
  }
}

// Wheel speed always reads positive, so while driving forward the forward IMU
// axis is the one whose acceleration moves together with the wheel's.
static void learn_axis(float a_wheel, float ax_ms2, float ay_ms2, float v_wheel, int throttle_pw) {
  if (axis != SLIP_AXIS_AUTO) return;
  if (throttle_pw < SLIP_LEARN_THROTTLE_MIN) return;        // might be reversing
  if (v_wheel < 0.15f && a_wheel < 0.5f) return;            // nothing happening
  if (fabsf(a_wheel) < 1.0f) return;                        // not informative
  // Only trust samples where the wheel and the body accelerate by about the
  // same amount (tyre has grip). Wheelspin/spin-down would teach the wrong sign.
  float a_h = sqrtf(ax_ms2 * ax_ms2 + ay_ms2 * ay_ms2);
  if (fabsf(fabsf(a_wheel) - a_h) > 0.5f * fmaxf(fabsf(a_wheel), a_h)) return;
  float aw = fmaxf(-15.0f, fminf(15.0f, a_wheel));          // don't let one spike decide
  learn_sx += aw * ax_ms2;
  learn_sy += aw * ay_ms2;
  learn_n++;
  if (learn_n < SLIP_LEARN_MIN_SAMPLES) return;

  float bx = fabsf(learn_sx), by = fabsf(learn_sy);
  float best = fmaxf(bx, by), other = fminf(bx, by);
  if (best < 50.0f || best < SLIP_LEARN_DOMINANCE * other) return;   // keep collecting
  if (bx >= by) axis = learn_sx > 0 ? SLIP_AXIS_X_POS : SLIP_AXIS_X_NEG;
  else          axis = learn_sy > 0 ? SLIP_AXIS_Y_POS : SLIP_AXIS_Y_NEG;
  st.axis_just_learned = true;
}

// ---------------------------------------------------------------- API
void slipSetup() {
  st = SlipState();
  st.type = SLIP_NONE;
  st.source = SLIP_SRC_NONE;
  hist_head = hist_count = 0;
  ax_f = ay_f = a_wheel_f = v_wheel_f = a_bias = 0;
  v_imu = still_s = wheel_zero_s = suspicious_s = 0;
  v_count = acc_count = 0;
  acc_type = SLIP_NONE;
  axis = SLIP_FWD_AXIS;
  learn_sx = learn_sy = 0;
  learn_n = 0;
  st.axis = axis;
  st.axis_known = (axis != SLIP_AXIS_AUTO);
}

const SlipState& slipUpdate(float ax_g, float ay_g, float az_g,
                            float gx_dps, float gy_dps, float gz_dps,
                            float v_wheel, int throttle_pw, float dt) {
  (void)az_g;
  st.started = st.ended = st.axis_just_learned = false;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;                 // guard against hiccups
  if (v_wheel < 0.0f) v_wheel = 0.0f;

  // --- IMU horizontal acceleration (light low-pass, ~30 ms)
  const float k_lp = dt / (0.03f + dt);
  ax_f += k_lp * (ax_g - ax_f);
  ay_f += k_lp * (ay_g - ay_f);
  const float a_horiz = sqrtf(ax_f * ax_f + ay_f * ay_f) * SLIP_G;
  const float gyr_mag = sqrtf(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);

  // --- wheel acceleration over the last SLIP_ACC_SPAN samples
  // A locked wheel reads exactly 0: let that through unsmoothed so lockups are seen at once.
  if (v_wheel < 0.01f) v_wheel_f = 0.0f;
  else v_wheel_f += (dt / (SLIP_WHEEL_LP_S + dt)) * (v_wheel - v_wheel_f);
  wheel_hist[hist_head] = v_wheel_f;
  dt_hist[hist_head] = dt;
  const int N = SLIP_ACC_SPAN + 1;
  hist_head = (hist_head + 1) % N;
  if (hist_count < N) hist_count++;
  float a_wheel = 0.0f, v_wheel_old = v_wheel_f;
  if (hist_count == N) {
    int oldest = hist_head;                                  // slot we'll overwrite next
    v_wheel_old = wheel_hist[oldest];
    float span = 0;
    for (int i = 1; i < N; i++) span += dt_hist[(oldest + i) % N];
    if (span > 1e-4f) a_wheel = (v_wheel_f - v_wheel_old) / span;
  }
  a_wheel_f += 0.5f * (a_wheel - a_wheel_f);

  // Is the wheel changing speed faster than the body could? (used by check 2,
  // and to keep wheelspin/lockup samples out of learning and the estimator)
  const float acc_ref_speed = fmaxf(v_wheel, v_wheel_old);
  const bool wheel_implausible = acc_ref_speed > SLIP_MIN_SPEED_MPS &&
                                 fabsf(a_wheel_f) > SLIP_ACC_WHEEL_MIN &&
                                 fabsf(a_wheel_f) - a_horiz > SLIP_ACC_MARGIN;

  // --- forward axis (learn if needed, only from samples where the wheel has grip)
  const bool was_known = (axis != SLIP_AXIS_AUTO);
  if (!wheel_implausible && st.type == SLIP_NONE)
    learn_axis(a_wheel_f, ax_f * SLIP_G, ay_f * SLIP_G, v_wheel, throttle_pw);
  st.axis = axis;
  st.axis_known = (axis != SLIP_AXIS_AUTO);
  const float a_fwd_raw = st.axis_known ? forward_accel_g(ax_g, ay_g) * SLIP_G : 0.0f;
  const float a_fwd = a_fwd_raw - a_bias;

  // --- car-speed estimate
  if (st.axis_known && was_known) {
    v_imu += a_fwd * dt;                                     // predict from IMU
    if (v_imu < 0.0f) v_imu = 0.0f;                          // encoder can't see reverse; forward only
    if (v_imu > 15.0f) v_imu = 15.0f;
  } else if (!wheel_implausible && st.type == SLIP_NONE) {
    v_imu = v_wheel;                                         // no axis yet: follow the wheel while it has grip
  }                                                          // (otherwise hold the last good value)

  // stationary -> car speed is 0 (zero-velocity update; stops drift)
  if (v_wheel < 0.01f) wheel_zero_s += dt; else wheel_zero_s = 0;
  if (v_wheel < 0.01f && a_horiz < SLIP_STILL_ACC_MS2 && gyr_mag < SLIP_STILL_GYR_DPS) still_s += dt;
  else still_s = 0;
  if (still_s >= SLIP_STILL_TIME_S || wheel_zero_s >= SLIP_WHEEL_ZERO_RESET_S) v_imu = 0.0f;
  // while sitting still, whatever forward accel we read is bias (e.g. parked on a slope)
  if (st.axis_known && still_s >= SLIP_STILL_TIME_S)
    a_bias += (dt / (0.5f + dt)) * (a_fwd_raw - a_bias);

  // pull toward wheel speed only while they agree (so a slip isn't "corrected away")
  const float diff = v_wheel - v_imu;
  if (fabsf(diff) < SLIP_V_DIFF_MPS && !wheel_implausible) {
    // PI observer: P pulls speed toward the wheel, I learns the accel bias
    // (IMU tilt on ramps, calibration error) so the estimate doesn't drift away.
    v_imu += diff * (dt / SLIP_FUSION_TAU_S);
    if (st.axis_known && v_wheel > 0.1f) {
      a_bias -= diff * dt / (SLIP_FUSION_TAU_S * SLIP_BIAS_TAU_S);
      if (a_bias >  2.0f) a_bias =  2.0f;                   // > 0.2 g of bias isn't credible
      if (a_bias < -2.0f) a_bias = -2.0f;
    }
    suspicious_s = 0;
  } else {
    suspicious_s += dt;
    if (suspicious_s > SLIP_MAX_EVENT_S) {                   // too long to be real slip: re-sync
      v_imu = v_wheel;
      suspicious_s = 0;
      v_count = 0;
    }
  }

  // --- check 1: velocity mismatch
  const float ratio = slipRatio(v_wheel, v_imu);
  const float ref = fmaxf(v_wheel, v_imu);
  SlipType v_type = SLIP_NONE;
  if (st.axis_known && ref > SLIP_MIN_SPEED_MPS &&
      fabsf(v_wheel - v_imu) > SLIP_V_DIFF_MPS && ratio > SLIP_RATIO_THRESH) {
    if (v_count < 255) v_count++;
    if (v_count >= SLIP_V_PERSIST) v_type = (v_wheel < v_imu) ? SLIP_BRAKING : SLIP_TRACTION;
  } else {
    v_count = 0;
  }

  // --- check 2: wheel accelerating/decelerating faster than the body can
  if (wheel_implausible) {
    if (acc_count < 255) acc_count++;
    if (acc_count >= SLIP_ACC_PERSIST) acc_type = (a_wheel_f < 0) ? SLIP_BRAKING : SLIP_TRACTION;
  } else {
    acc_count = 0;
    acc_type = SLIP_NONE;
  }

  // --- combine
  SlipType now_type = (v_type != SLIP_NONE) ? v_type : acc_type;
  SlipSource src = SLIP_SRC_NONE;
  if (v_type != SLIP_NONE && acc_type != SLIP_NONE) src = SLIP_SRC_BOTH;
  else if (v_type != SLIP_NONE)                     src = SLIP_SRC_VELOCITY;
  else if (acc_type != SLIP_NONE)                   src = SLIP_SRC_ACCEL;

  const bool was = (st.type != SLIP_NONE);
  const bool is  = (now_type != SLIP_NONE);
  if (is && !was) { st.started = true; st.event_s = 0; st.peak_ratio = 0; }
  if (!is && was) { st.ended = true; }
  if (is) {
    st.event_s += dt;
    // a locked wheel reads 0 -> ratio 1. For accel-only detections before the
    // axis is known, report how hard the wheel is changing vs the body instead.
    float r = st.axis_known ? ratio : fminf(1.0f, (fabsf(a_wheel_f) - a_horiz) / fmaxf(fabsf(a_wheel_f), 1e-3f));
    if (r > st.peak_ratio) st.peak_ratio = r;
  }

  st.type    = now_type;
  st.source  = src;
  st.v_wheel = v_wheel;
  st.v_car   = v_imu;
  st.ratio   = st.axis_known ? ratio : 0.0f;
  st.a_wheel = a_wheel_f;
  st.a_horiz = a_horiz;
  st.a_fwd   = a_fwd;
  st.a_bias  = a_bias;
  return st;
}

const SlipState& slipGetState() { return st; }
bool  slipIsActive()            { return st.type != SLIP_NONE; }
float slipGetCarSpeed()         { return st.v_car; }

// ---------------------------------------------------------------- LED
void slipIndicatorBegin(int pin) {
  led_pin = pin;
  led_on = false;
#ifdef ARDUINO
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
#endif
}

void slipIndicatorUpdate(bool slip_now, unsigned long now_ms) {
  if (led_pin < 0) return;
  if (slip_now) led_last_slip_ms = now_ms;
  bool want = slip_now || (led_on && (now_ms - led_last_slip_ms) < SLIP_LED_HOLD_MS);
  if (want != led_on) {
    led_on = want;
#ifdef ARDUINO
    digitalWrite(led_pin, led_on ? HIGH : LOW);
#endif
  }
}
