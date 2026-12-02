#pragma once

/* Steering & Throttle PWM values */
#define STEER_MIN       1094
#define STEER_STRAIGHT  1461
#define STEER_MAX       1828

#define ESC_MIN         1206
#define ESC_STILL       1397
#define ESC_MAX         1598

/* IMU values */
#define IMU_BAUD        115200
#define IMU_I2C_CLK     400000
#define DEG_TO_RAD      0.01745329252  // PI / 180
#define IMU_AD0_VAL     1              // Default value of the last bit of the I2C address of the SparkFun 9DoF IMU
#define IMU_QUAT_SCALE  1073741824.0

/* Jetson values */
#define JETSON_I2C_ADDR 0x08
#define HANDSHAKE_RECV1 1010 
#define HANDSHAKE_RECV2 1001
#define HANDSHAKE_VAL1  1461
#define HANDSHAKE_VAL2  1397

