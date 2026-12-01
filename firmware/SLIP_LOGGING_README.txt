MIE1050 RC CAR - SLIP DATA LOGGING FIRMWARE
==========================================

Configuration in this update
-----------------------------
- IMU accelerometer + gyroscope output data rate: 225 Hz
  - ICM-20948 filtered-path ODR = 1125 / (1 + sample-rate divider)
  - divider = 4
- Serial data logging target: 100 Hz (10 ms)
- Wheel RPM / wheel speed estimate refresh: 100 Hz (10 ms)
- Quaternion/DMP setup and quaternion reads are disabled.
- Throttle PWM is logged; steering PWM is not.
- Encoder RPM is estimated from the time between encoder pulses rather than
  a short fixed-window pulse count. This improves low-speed resolution.
- The IMU timestamp is captured when a fresh accel/gyro sample is read.

CSV columns
-----------
timestamp_us,
accel_x_g, accel_y_g, accel_z_g,
gyro_x_dps, gyro_y_dps, gyro_z_dps,
throttle_pwm_us,
encoder_count, wheel_rpm, wheel_speed_mps

Notes
-----
1. The 100 Hz logger is a target, not a guarantee. Verify the actual rate from
   timestamp differences in the saved CSV. Repeated timestamps indicate the
   IMU sample had not updated between output rows; large gaps indicate missed
   or delayed logging.
2. The ICM-20948 can produce filtered accel/gyro data at up to 1125 Hz, but
   the Arduino does not log at that rate. This configuration uses 225 Hz IMU
   ODR and outputs at 100 Hz.
3. Encoder RPM is only refreshed in the main loop at 100 Hz, but the estimate
   changes only when new encoder pulses arrive. The estimate returns to zero
   after the pulse timeout.
4. Wheel speed is peripheral speed calculated from encoder RPM and the
   configured CAR_WHEEL_DIAMETER_M. A single encoder does not measure the
   vehicle's true ground speed.
5. Setup diagnostics are printed before the CSV header. Begin saving/parsing
   data from the header line.
6. Compile and test on the actual Arduino Nano ESP32 before running the car.
   This archive was checked for source consistency, but an Arduino build could
   not be run in this environment.
