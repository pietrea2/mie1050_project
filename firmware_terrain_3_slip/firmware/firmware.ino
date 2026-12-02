#include "IMU.h"
#include "ISR.h"
#include "jetson_i2c.h"
#include "wheel_encoder.h"
#include "defined_values.h"
#include "debug.h"
#include "slip_detector.h"

// Terrain classifier (random forest from surface_rf.py / emlearn).
// SC_SELFTEST adds a one-time check at boot that the C feature code matches Python.
#define SC_SELFTEST
#include "surface_classifier.h"

/*
Set to false to let Jetson control the car
Set to true to let remote controller control the car (for testing purposes)
*/
bool use_remote_controller = true;
bool run_classifier_selftest = true;   // print the classifier self-test result at boot
bool print_loop_time = false;
bool print_slip_debug = false;          // stream wheel/car speed + accels at 20 Hz (for tuning slip thresholds)

// Terrain classification
static const char* const TERRAIN_NAMES[SC_NCLASSES] = { "basement", "carpet", "hallway", "sidewalk" };
static_assert(SC_NCLASSES == 4, "update TERRAIN_NAMES to match surface_config.h");
int  terrain_class = -1;              // latest smoothed class, -1 = none yet
bool terrain_stopped_printed = false; // print "stopped" once per stop, not every window

unsigned long loop_time = 0;
unsigned long loop_start = 0;

// 1. IMU vars
uint8_t read_IMU = 1;  // Accel + Gyro only; quaternion/DMP not used
IMU imu(D12, D11, IMU_I2C_CLK);

// 2. Steering vars
Servo steer_servo_obj;
servo_pins steer_servo { D3, D5, steer_servo_obj };

// 3. ESC vars
Servo esc_servo_obj;
servo_pins esc_servo { D2, D4, esc_servo_obj };

// 4. Wheel encoder vars
float wheel_rpm = 0;
float wheel_speed_mps = 0;                        // car speed in m/s (no direction)
unsigned long wheel_last_ms = 0;
const unsigned long WHEEL_RPM_PERIOD_MS = 10;    // refresh RPM/speed estimate at 100 Hz

// 5. Classifier sampling
// The training logs were recorded at this 100 Hz rate (one row every 10 ms),
// so the classifier must be fed at exactly the same rate.
unsigned long classify_last_ms = 0;
const unsigned long CLASSIFY_PERIOD_MS = 10;      // 100 Hz, same as the logging rate

// 6. Slip detection (slip_detector.h). The built-in LED is now the slip
// indicator: ON when slip is detected, OFF 2 s after the last slip sample.
unsigned long slip_last_us = 0;
uint8_t slip_debug_div = 0;

// CMA (Cumulative Moving Average) vars
CMA_vars cma_steer { 22, 22, 0, NULL, 0 };
CMA_vars cma_throttle { 22, 22, 0, NULL, 0 };

void setup(){

  Serial.begin(115200);
  // Wait up to 3 s for the serial monitor, then carry on without it.
  // (while(!Serial){} would stop the car from ever starting without a PC.)
  unsigned long serial_wait_start = millis();
  // (availableForWrite() instead of `Serial`: on this board `Serial` can stay
  //  false even with the monitor open - see ISR.cpp.)
  while (!Serial.availableForWrite() && millis() - serial_wait_start < 3000) { delay(10); }

  // Tell us why the board last started. If you see anything other than
  // POWERON / SW (upload) here, the board crashed or browned out and rebooted.
  Serial.printf("\n0. Reset reason: %d (1=POWERON 3=SW 4=PANIC 5=INT_WDT 6=TASK_WDT 9=BROWNOUT)\n", (int)esp_reset_reason());

  slipIndicatorBegin(LED_BUILTIN);      // LED off until slip is detected

  // 1. IMU Setup
  imu.IMU_setup();
  IMU_read_mode(read_IMU);
  imu.calibrate_accelerometer(2000);
  imu.calibrate_gyroscope(2000);

  // 2. Steering Setup
  servo_init(&steer_servo, STEER_MIN, STEER_MAX, STEER_STRAIGHT);
  isr_vars_init(&steer_data, 0, 0, STEER_STRAIGHT);
  Serial.printf("\n4. Steering Servo Initialized");
  delay(500);

  // 3. ESC Setup
  servo_init(&esc_servo, ESC_MIN, ESC_MAX, ESC_STILL);
  isr_vars_init(&esc_data, 0, 0, ESC_STILL);
  Serial.printf("\n5. ESC Servo Initialized");
  delay(500);

  // 4. Interrupt Setup (PWM Calculation)
  attachInterrupt(digitalPinToInterrupt(steer_servo.rcv_pin), steer_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(esc_servo.rcv_pin), esc_isr, CHANGE);
  Serial.printf("\n6. PWM Interrupts Initialized");
  delay(500);

  // 5. Wheel Encoder Setup
  wheelEncoderSetup();
  Serial.printf("\n7. Wheel Encoder Initialized");
  delay(500);

  // 6. I2C (connection to Jetson) Setup
  if( !use_remote_controller ) jetson_I2C_setup();
  else Serial.printf("\n8. Remote Controller in Use, Skipping Jetson I2C Setup\n");

  // 7. Terrain classifier
  if( run_classifier_selftest ){
    Serial.printf("\n9. Terrain classifier self-test:\n");
    surface_selftest();
  }
  Serial.printf("\n10. Terrain classifier running (window %d samples = %.2f s at 100 Hz, new result every %.2f s)\n",
                SC_WIN, SC_WIN * CLASSIFY_PERIOD_MS / 1000.0f, SC_STRIDE * CLASSIFY_PERIOD_MS / 1000.0f);

  // 8. Slip detector
  slipSetup();
  slip_last_us = micros();
  if( slipGetState().axis_known )
    Serial.printf("\n11. Slip detector running (forward axis fixed to %s), LED = slip indicator\n", slipAxisName(slipGetState().axis));
  else
    Serial.printf("\n11. Slip detector running (forward axis will be learned on the first drive), LED = slip indicator\n");
}


void loop(){

  loop_start = micros();

  // Read IMU
  imu.IMU_read();
  // Quaternion/DMP read intentionally disabled: slip logging uses accel + gyro only.

  // Wheel encoder: recompute RPM and speed at a fixed rate
  if( millis() - wheel_last_ms >= WHEEL_RPM_PERIOD_MS ){
    wheel_last_ms = millis();
    wheel_rpm = wheelEncoderGetRPM();
    wheel_speed_mps = wheelEncoderRPMToSpeed(wheel_rpm);
  }

  // CMA Average of received PWM values from remote controller
  cma_steer.new_ave = calculate_CMA(&cma_steer.last_ave, steer_data.pw, &cma_steer.counter, cma_steer.max_count, cma_steer.min_count);
  cma_throttle.new_ave = calculate_CMA(&cma_throttle.last_ave, esc_data.pw, &cma_throttle.counter, cma_throttle.max_count, cma_throttle.min_count);

  // Remote Controller
  if( use_remote_controller ){
    steer_servo.servo_obj.writeMicroseconds(cma_steer.new_ave);
    esc_servo.servo_obj.writeMicroseconds(cma_throttle.new_ave);
    // throttle speeds:
    /*
    stop: 1397
    1st speed: 1450 (0.347m/s) // 1475 (NEW, hallway, carpet, basement)
    2nd speed: 1490 (0.670m/s)
    3rd speed: 1520 (1.001m/s)
    4th speed: 1540 (1.284m/s)
    5th speed: 1585 (2.226m/s)
    */
//    if( esc_data.pw >= 1590 ) esc_servo.servo_obj.writeMicroseconds(1397);
//    else esc_servo.servo_obj.writeMicroseconds(1585);
  }
  // Jetson
  else {
    steer_servo.servo_obj.writeMicroseconds(steer_pw_jetson);
    esc_servo.servo_obj.writeMicroseconds(esc_pw_jetson);
  }

  // Send any queued serial output (a little each loop, never blocks)
  serial_pump();

  // Terrain classifier: one sample every CLASSIFY_PERIOD_MS, same values and
  // units the old CSV logger printed (accel in g, gyro in deg/s, speed in m/s)
  bool sample_now = false;
  if( millis() - classify_last_ms >= CLASSIFY_PERIOD_MS ){
    classify_last_ms = millis();
    sample_now = true;
  }

  if( sample_now ){
    int cls = surface_push(imu.get_acc_x() / 1000.0f, imu.get_acc_y() / 1000.0f, imu.get_acc_z() / 1000.0f,
                           imu.get_gyr_x(), imu.get_gyr_y(), imu.get_gyr_z(),
                           wheel_speed_mps);
    char line[64];
    int len = 0;
    if( cls >= 0 ){                                   // new smoothed result (every SC_STRIDE samples)
      terrain_class = cls;
      terrain_stopped_printed = false;
      len = snprintf(line, sizeof(line), "Terrain: %s (v=%.2f m/s)\r\n", TERRAIN_NAMES[cls], wheel_speed_mps);
    }
    else if( cls == -2 && !terrain_stopped_printed ){ // car stopped: say so once
      terrain_stopped_printed = true;
      len = snprintf(line, sizeof(line), "Terrain: stopped\r\n");
    }
    if (len > 0) serial_write_nonblocking(line, (size_t)min(len, (int)sizeof(line) - 1));

    // Slip detection: same 100 Hz tick, same units as the classifier
    unsigned long now_us = micros();
    float slip_dt = (now_us - slip_last_us) / 1000000.0f;
    slip_last_us = now_us;
    int throttle_sent = use_remote_controller ? (int)cma_throttle.new_ave : (int)esc_pw_jetson;
    const SlipState& slip = slipUpdate(imu.get_acc_x() / 1000.0f, imu.get_acc_y() / 1000.0f, imu.get_acc_z() / 1000.0f,
                                       imu.get_gyr_x(), imu.get_gyr_y(), imu.get_gyr_z(),
                                       wheel_speed_mps, throttle_sent, slip_dt);
    slipIndicatorUpdate(slip.type != SLIP_NONE, millis());

    char sline[112];
    int slen = 0;
    if( slip.axis_just_learned ){
      slen = snprintf(sline, sizeof(sline), "Slip: forward axis learned = %s\r\n", slipAxisName(slip.axis));
      if (slen > 0) serial_write_nonblocking(sline, (size_t)min(slen, (int)sizeof(sline) - 1));
    }
    if( slip.started ){
      slen = snprintf(sline, sizeof(sline), "SLIP DETECTED: %s (wheel %.2f m/s, car %.2f m/s, wheel accel %.1f m/s^2)\r\n",
                      slipTypeName(slip.type), slip.v_wheel, slip.v_car, slip.a_wheel);
      if (slen > 0) serial_write_nonblocking(sline, (size_t)min(slen, (int)sizeof(sline) - 1));
    }
    if( slip.ended ){
      slen = snprintf(sline, sizeof(sline), "Slip ended: %.2f s, peak slip ratio %.2f\r\n", slip.event_s, slip.peak_ratio);
      if (slen > 0) serial_write_nonblocking(sline, (size_t)min(slen, (int)sizeof(sline) - 1));
    }
    if( print_slip_debug && ++slip_debug_div >= 5 ){   // 20 Hz
      slip_debug_div = 0;
      slen = snprintf(sline, sizeof(sline), "slipdbg v_w=%.2f v_car=%.2f ratio=%.2f a_w=%.1f a_h=%.1f a_fwd=%.1f axis=%s slip=%d\r\n",
                      slip.v_wheel, slip.v_car, slip.ratio, slip.a_wheel, slip.a_horiz, slip.a_fwd,
                      slipAxisName(slip.axis), (int)slip.type);
      if (slen > 0) serial_write_nonblocking(sline, (size_t)min(slen, (int)sizeof(sline) - 1));
    }
  }

  if( print_loop_time && sample_now ){
    loop_time = micros() - loop_start;
    char line[64];
    int len = snprintf(line, sizeof(line), "Loop time: %lu us %.6f s\r\n", loop_time, loop_time / 1000000.0f);
    if (len > 0) serial_write_nonblocking(line, (size_t)min(len, (int)sizeof(line) - 1));
  }

}
