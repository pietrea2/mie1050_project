#pragma once

#include "ICM_20948.h"
#include "debug.h"

void IMU_read_mode(int read_mode);

extern volatile float ACC_BIAS_X;
extern volatile float ACC_BIAS_Y;
extern volatile float ACC_BIAS_Z;
extern volatile float GYR_BIAS_X;
extern volatile float GYR_BIAS_Y;
extern volatile float GYR_BIAS_Z;

class IMU {

    public:
        IMU(int SDA_pin, int SCL_pin, int i2c_clk_freq);

        void IMU_setup();
        void calibrate_accelerometer(int samples);
        void calibrate_gyroscope(int samples);
        void IMU_read();
        void IMU_read_quaternion();

        // Data Accessors
        float get_quat_w() { return _quat_w; }
        float get_quat_x() { return _quat_x; }
        float get_quat_y() { return _quat_y; }
        float get_quat_z() { return _quat_z; }

        float get_acc_x() { return _acc_x; }
        float get_acc_y() { return _acc_y; }
        float get_acc_z() { return _acc_z; }

        float get_gyr_x() { return _gyr_x; }
        float get_gyr_y() { return _gyr_y; }
        float get_gyr_z() { return _gyr_z; }

        float get_mag_x() { return _mag_x; }
        float get_mag_y() { return _mag_y; }
        float get_mag_z() { return _mag_z; }

        float get_temp() { return _temp; }

        unsigned long get_timestamp() { return _timestamp; }
        
    private:
        int _SDA_pin;
        int _SCL_pin;
        int _i2c_clk_freq;
        
        // IMU Data
        unsigned long _timestamp = 0;  // micros() timestamp of most recently acquired AGMT sample
        float _acc_x, _acc_y, _acc_z;  // milli g's
        float _gyr_x, _gyr_y, _gyr_z;  // degrees per second
        float _mag_x, _mag_y, _mag_z;  // micro teslas
        float _temp;

        // Quaternion data
        float _quat_w, _quat_x, _quat_y, _quat_z;
};