#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>
#include "debug.h"

struct ISR_data {

    volatile uint8_t cur_sig;
    volatile uint8_t prev_sig;
    volatile unsigned long start_time;
    volatile uint16_t pw;
};

struct servo_pins {

    uint8_t rcv_pin;
    uint8_t ctrl_pin;
    Servo servo_obj;
};

struct EMA_vars {

    uint16_t ave_count;
    float smooth_factor;
    int new_ave;
    int run_ave;
    uint16_t counter;
};

struct CMA_vars {

    uint16_t max_count, min_count;
    uint16_t counter;
    uint16_t new_ave;
    uint16_t last_ave;
};


extern ISR_data steer_data;
extern ISR_data esc_data;
extern servo_pins esc_servo;
extern servo_pins steer_servo;

// Servo functions
void servo_init(servo_pins *servo, int min_pw, int max_pw, int init_pw);

// ISR functions that detect change in digital pins (for Servo and ESC PWM)
void isr_vars_init(ISR_data *var, int cur, int prev, int init_pw);
void steer_isr();
void esc_isr();

// Averaging Functions for Remote Control PWM Signal
void calculate_EMA(uint16_t new_pw, int *pw_ave, int *run_ave, float smooth_factor, uint16_t *ave_count, uint16_t ave_count_max);
int  calculate_CMA(uint16_t *prev_ave, uint16_t new_val, uint16_t *count, uint16_t max_count, uint16_t min_count);

// Printing data to serial (never blocks; drops the line if the queue is full)
bool serial_write_nonblocking(const char *line, size_t len);   // queue a whole line
void serial_pump();                                            // send queued bytes; call every loop()
void print_selected_data(
  bool print_quat, float *quat,
  bool print_accel, float *acc,
  bool print_gyro, float *gyr,
  bool print_magn, float *mag,
  bool print_steer_throttle, int steer, int throttle,
  bool print_wheel, uint32_t wheel_count, float wheel_rpm, float wheel_speed, float wheel_dist,
  bool print_timestamp, unsigned long timestamp
);