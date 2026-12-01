#include "IMU.h"
#include "ISR.h"
#include "jetson_i2c.h"
#include "wheel_encoder.h"
#include "defined_values.h"
#include "debug.h"

/*
Set to false to let Jetson control the car
Set to true to let remote controller control the car (for testing purposes)
*/
bool use_remote_controller = true;
bool print_timestamp = true;
bool print_data = true;
bool print_quat = false;
bool print_accel = true;
bool print_gyro = true;
bool print_magn = false;
bool print_throttle = false;
bool print_wheel = true;
bool print_loop_time = false;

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

// 5. Print / debug vars
// loop() runs ~1000x per second. Printing every pass floods the USB serial
// port; once the PC can't keep up, every Serial.print() blocks and loop()
// stalls, so the servos stop being updated. Print at a fixed rate instead.
unsigned long print_last_ms = 0;
const unsigned long PRINT_PERIOD_MS = 10;         // 100 Hz target

// Heartbeat LED: keeps blinking as long as loop() is running.
// If serial stops but the LED keeps blinking -> it's only the serial port.
// If the LED stops too -> loop() itself is stuck (or the board crashed).
unsigned long heartbeat_last_ms = 0;
bool heartbeat_state = false;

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

  pinMode(LED_BUILTIN, OUTPUT);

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

  // CSV header for slip-data recordings (skip setup diagnostics above it).
  Serial.println("timestamp_us,accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,throttle_pwm_us,encoder_count,wheel_rpm,wheel_speed_mps");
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

  // Heartbeat
  if( millis() - heartbeat_last_ms >= 250 ){
    heartbeat_last_ms = millis();
    heartbeat_state = !heartbeat_state;
    digitalWrite(LED_BUILTIN, heartbeat_state);
  }

  // Send any queued serial output (a little each loop, never blocks)
  serial_pump();

  // Only print at PRINT_PERIOD_MS, not every loop
  bool print_now = false;
  if( millis() - print_last_ms >= PRINT_PERIOD_MS ){
    print_last_ms = millis();
    print_now = true;
  }

  if( print_data && print_now ){
    float quat_data[] = { imu.get_quat_w(), imu.get_quat_x(), imu.get_quat_y(), imu.get_quat_z() };
    float acc_data[] = { imu.get_acc_x()/1000.0, imu.get_acc_y()/1000.0, imu.get_acc_z()/1000.0 };
    float gyr_data[] = { imu.get_gyr_x(), imu.get_gyr_y(), imu.get_gyr_z() };
    float mag_data[] = { imu.get_mag_x(), imu.get_mag_y(), imu.get_mag_z() };
    unsigned long timestamp = imu.get_timestamp();  // timestamp of latest acquired IMU sample

    print_selected_data(print_quat, quat_data,
                        print_accel, acc_data,
                        print_gyro, gyr_data,
                        print_magn, mag_data,
                        print_throttle, cma_throttle.new_ave,
                        print_wheel, wheelEncoderGetCount(), wheel_rpm, wheel_speed_mps, wheelEncoderGetDistance(),
                        print_timestamp, timestamp);
  }

  if( print_loop_time && print_now ){
    loop_time = micros() - loop_start;
    char line[64];
    int len = snprintf(line, sizeof(line), "Loop time: %lu us %.6f s\r\n", loop_time, loop_time / 1000000.0f);
    if (len > 0) serial_write_nonblocking(line, (size_t)min(len, (int)sizeof(line) - 1));
  }

}
