#include "jetson_i2c.h"
#include "defined_values.h"
#include <Wire.h>

// 0. Jetson vars
String received_data = "";                            // Stores incoming data from Jetson
volatile bool send_handshake = false;

volatile uint16_t steer_pw_jetson = STEER_STRAIGHT;
volatile uint16_t esc_pw_jetson = ESC_STILL;

uint16_t last_steer_pw_recv = STEER_STRAIGHT;
uint16_t sec_last_steer_pw_recv = STEER_STRAIGHT;
uint16_t last_esc_pw_recv = ESC_STILL;
uint16_t sec_last_esc_pw_recv = ESC_STILL;

int pw_in_steer_bounds(int pw){
  return (pw <= STEER_MAX && pw >= STEER_MIN);
}

int pw_in_throttle_bounds(int pw){
  return (pw <= ESC_MAX && pw >= ESC_MIN);
}

void jetson_I2C_setup() {
  Wire.setBufferSize(64);
  Wire.begin(JETSON_I2C_ADDR);                        // Set Arduino as I2C Slave
  Wire.onRequest(jetson_request_event);               // Set up write and read functions
  Wire.onReceive(jetson_receive_event);
  DEBUG_PRINTL("\n7. Jetson I2C Connection Setup Complete\n");
  delay(1000);
}

// Send data to Jetson when requested
void jetson_request_event() {

  if(send_handshake){
    uint16_t handshake_val_1 = HANDSHAKE_VAL1;
    uint16_t handshake_val_2 = HANDSHAKE_VAL2;
    Wire.write((uint8_t*)&handshake_val_1, 2);
    Wire.write((uint8_t*)&handshake_val_2, 2);
    send_handshake = false;
  }
  else{

    // Send IMU quaternion + accelerometer data
    float quat_data[] = {imu.get_quat_w(), imu.get_quat_x(), imu.get_quat_y(), imu.get_quat_z()};
    float acc_data[] = { imu.get_acc_x()/1000.0, imu.get_acc_y()/1000.0, imu.get_acc_z()/1000.0 };
    float gyr_data[] = { imu.get_gyr_x(), imu.get_gyr_y(), imu.get_gyr_z() };
    float mag_data[] = { imu.get_mag_x(), imu.get_mag_y(), imu.get_mag_z() };
    unsigned long timestamp = imu.get_timestamp();

    /*
    Serial.printf("%lf, %lf, %lf, %lf, ", quat_data[0], quat_data[1], quat_data[2], quat_data[3]);
    Serial.printf("%lf, %lf, %lf, ", acc_data[0], acc_data[1], acc_data[2]);
    Serial.printf("%lf, %lf, %lf, ", gyr_data[0], gyr_data[1], gyr_data[2]);
    Serial.printf("%lf, %lf, %lf, ", mag_data[0], mag_data[1], mag_data[2]);
    Serial.print(cma_throttle.new_ave); Serial.print(", ");
    Serial.print(cma_steer.new_ave);
    Serial.printf(", %lu\n", timestamp);
    */

    // Send data to I2C bus:
    // w, x, y, z, ax, ay, az, gx, gy, gz, mx, my, mz, timestamp, throttle, steer
    Wire.write((uint8_t*)&quat_data, sizeof(quat_data));
    Wire.write((uint8_t*)&acc_data, sizeof(acc_data));
    Wire.write((uint8_t*)&gyr_data, sizeof(gyr_data));
    Wire.write((uint8_t*)&mag_data, sizeof(mag_data));
    Wire.write((uint8_t*)&timestamp, sizeof(timestamp));
    Wire.write((uint8_t*)&cma_throttle.new_ave, 2);
    Wire.write((uint8_t*)&cma_steer.new_ave, 2);

  }
}

// Receive data from Jetson
void jetson_receive_event(int num_bytes) {

  //1. String version
  received_data = "";    // Clear previous data
  while (Wire.available()) received_data += (char)Wire.read();

  uint16_t steer_pw_recv = received_data.substring(2, 6).toInt();
  uint16_t esc_pw_recv = received_data.substring(6, 10).toInt();

  if(steer_pw_recv == HANDSHAKE_RECV1 && esc_pw_recv == HANDSHAKE_RECV2){
    Serial.println("\nHandshake received!!!");
    Serial.println("Sending Confirmation Back to Jetson...\n");
    //delay(5000);
    send_handshake = true;
    return;
  }

  // Shift the values to keep last two history
  sec_last_steer_pw_recv = last_steer_pw_recv;
  last_steer_pw_recv = steer_pw_recv;
  sec_last_esc_pw_recv = last_esc_pw_recv;
  last_esc_pw_recv = esc_pw_recv;

  // When Jetson sends 0 values:
  if (last_steer_pw_recv == 0) steer_pw_recv = sec_last_steer_pw_recv;
  if (last_esc_pw_recv == 0) esc_pw_recv = sec_last_esc_pw_recv;

  // Double check if PWM values are within bounds:
  if( pw_in_steer_bounds(steer_pw_recv) ) steer_pw_jetson = steer_pw_recv;
  if( pw_in_throttle_bounds(esc_pw_recv) ) esc_pw_jetson = esc_pw_recv;
}
