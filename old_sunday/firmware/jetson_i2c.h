#pragma once

#include <Arduino.h>
#include "IMU.h"
#include "ISR.h"
#include "debug.h"

extern volatile uint16_t steer_pw_jetson;
extern volatile uint16_t esc_pw_jetson;
extern IMU imu;
extern CMA_vars cma_steer;
extern CMA_vars cma_throttle;

void jetson_I2C_setup();
void jetson_request_event();
void jetson_receive_event(int num_bytes);
int  pw_in_steer_bounds(int pw);
int  pw_in_throttle_bounds(int pw);