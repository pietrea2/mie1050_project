#include "ICM_20948.h"
#include <Wire.h>
#include "IMU.h"
#include "defined_values.h"

ICM_20948_I2C _my_ICM;          // SparkFun_ICM-20948 (IMU) object

volatile float ACC_BIAS_X;
volatile float ACC_BIAS_Y;
volatile float ACC_BIAS_Z;
volatile float GYR_BIAS_X;
volatile float GYR_BIAS_Y;
volatile float GYR_BIAS_Z;

void IMU_read_mode(int read_mode){
  
  if(read_mode == 0)      DEBUG_PRINTL("\n2. IMU Read Mode: None");
  else if(read_mode == 1) DEBUG_PRINTL("\n2. IMU Read Mode: Accel, Gyro, Mag");
  else if(read_mode == 2) DEBUG_PRINTL("\n2. IMU Read Mode: W, X, Y, Z (Quanternions)");

  delay(1000);
}

IMU::IMU(int SDA_pin, int SCL_pin, int i2c_clk_freq ){

  _SDA_pin = SDA_pin;
  _SCL_pin = SCL_pin;
  _i2c_clk_freq = i2c_clk_freq;
}

void IMU::IMU_setup(){

  Serial.printf("1. IMU Setup: ");

  Wire1.begin(_SDA_pin, _SCL_pin);       // Initializing 2nd I2C Bus (D12, D11) = (SDA, SCL)
  Wire1.setClock(_i2c_clk_freq);

  bool initialized = false;
  while (!initialized){

    _my_ICM.begin(Wire1, IMU_AD0_VAL);

    if (_my_ICM.status != ICM_20948_Stat_Ok){
      Serial.printf("IMU Setup trying again...");
      delay(100);
    }
    else initialized = true;
  }


  // Tues Aug 19th 2025 - testing deeper configs
  // SW reset to make sure the device starts in a known state
  _my_ICM.swReset();
  if (_my_ICM.status != ICM_20948_Stat_Ok){
    DEBUG_PRINTL("Software Reset returned: ");
    DEBUG_PRINTL(_my_ICM.statusString());
  }
  delay(250);

  // Now wake the sensor up
  _my_ICM.sleep(false);
  _my_ICM.lowPower(false);

  // The next few configuration functions accept a bit-mask of sensors for which the settings should be applied.
  // Set Gyro and Accelerometer to a particular sample mode
  // options: ICM_20948_Sample_Mode_Continuous
  //          ICM_20948_Sample_Mode_Cycled
  _my_ICM.setSampleMode((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), ICM_20948_Sample_Mode_Continuous);
  if (_my_ICM.status != ICM_20948_Stat_Ok){
    DEBUG_PRINTL("c) Setting Sample Mode returned: ");
    DEBUG_PRINTL(_my_ICM.statusString());
  }

  // Set full scale ranges for both acc and gyr
  ICM_20948_fss_t myFSS; // This uses a "Full Scale Settings" structure that can contain values for all configurable sensors
  myFSS.a = gpm2; // (ICM_20948_ACCEL_CONFIG_FS_SEL_e)
                  // gpm2
                  // gpm4
                  // gpm8
                  // gpm16

  myFSS.g = dps250; // (ICM_20948_GYRO_CONFIG_1_FS_SEL_e)
                    // dps250
                    // dps500
                    // dps1000
                    // dps2000

  _my_ICM.setFullScale((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myFSS);
  if (_my_ICM.status != ICM_20948_Stat_Ok){
    DEBUG_PRINTL("d) Setting Full Scale Range returned: ");
    DEBUG_PRINTL(_my_ICM.statusString());
  }

  // Set up Digital Low-Pass Filter configuration
  ICM_20948_dlpcfg_t myDLPcfg;    // Similar to FSS, this uses a configuration structure for the desired sensors
  myDLPcfg.a = acc_d23bw9_n34bw4; // (ICM_20948_ACCEL_CONFIG_DLPCFG_e)
                                  // acc_d473bw_n499bw  DEFAULT
                                  // acc_d246bw_n265bw      - means 3db bandwidth is 246 hz and nyquist bandwidth is 265 hz
                                  // acc_d111bw4_n136bw
                                  // acc_d50bw4_n68bw8
                                  // acc_d23bw9_n34bw4
                                  // acc_d11bw5_n17bw
                                  // acc_d5bw7_n8bw3        - means 3 db bandwidth is 5.7 hz and nyquist bandwidth is 8.3 hz

  myDLPcfg.g = gyr_d23bw9_n35bw9; // (ICM_20948_GYRO_CONFIG_1_DLPCFG_e)
                                    // gyr_d361bw4_n376bw5 DEFAULT
                                    // gyr_d196bw6_n229bw8
                                    // gyr_d151bw8_n187bw6
                                    // gyr_d119bw5_n154bw3
                                    // gyr_d51bw2_n73bw3
                                    // gyr_d23bw9_n35bw9
                                    // gyr_d11bw6_n17bw8
                                    // gyr_d5bw7_n8bw9

  _my_ICM.setDLPFcfg((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myDLPcfg);
  if (_my_ICM.status != ICM_20948_Stat_Ok){
    DEBUG_PRINTL("e) Digital Low-Pass Filter configuration returned: ");
    DEBUG_PRINTL(_my_ICM.statusString());
  }

  // Choose whether or not to use DLPF
  // Here we're also showing another way to access the status values, and that it is OK to supply individual sensor masks to these functions
  ICM_20948_Status_e accDLPEnableStat = _my_ICM.enableDLPF(ICM_20948_Internal_Acc, true);
  ICM_20948_Status_e gyrDLPEnableStat = _my_ICM.enableDLPF(ICM_20948_Internal_Gyr, true);
  
  // Choose whether or not to start the magnetometer
  _my_ICM.startupMagnetometer();
  if (_my_ICM.status != ICM_20948_Stat_Ok){
    DEBUG_PRINTL("StartupMagnetometer returned: ");
    DEBUG_PRINTL(_my_ICM.statusString());
  }

  /* Additional IMU setup for quaternion reading */
  bool success = true;
  success &= (_my_ICM.initializeDMP() == ICM_20948_Stat_Ok);
  success &= (_my_ICM.enableDMPSensor(INV_ICM20948_SENSOR_ORIENTATION) == ICM_20948_Stat_Ok);
  success &= (_my_ICM.setDMPODRrate(DMP_ODR_Reg_Quat9, 0) == ICM_20948_Stat_Ok);
  success &= (_my_ICM.enableFIFO() == ICM_20948_Stat_Ok);
  success &= (_my_ICM.enableDMP() == ICM_20948_Stat_Ok);
  success &= (_my_ICM.resetDMP() == ICM_20948_Stat_Ok);
  success &= (_my_ICM.resetFIFO() == ICM_20948_Stat_Ok);
  if (success) DEBUG_PRINTL("f) DMP enabled! (IMU Quaternion Setup Successful)");
  else{
    DEBUG_PRINTL("Enable DMP failed! (IMU Quaternion Setup UN-successful)");
    DEBUG_PRINTL("Please check that you have uncommented line 29 (#define ICM_20948_USE_DMP) in ICM_20948_C.h...");  
  }
  Serial.println("IMU initialized and successfuly setup :)");

  #ifdef ICM_20948_USE_DMP
    Serial.println("DMP ENABLED");
  #else
    Serial.println("DMP NOT ENABLED");
  #endif

}

void IMU::calibrate_accelerometer(int samples) {

  Serial.println("\n3.a) Callibrating Accelerometer:");

  ACC_BIAS_X = 0, ACC_BIAS_Y = 0, ACC_BIAS_Z = 0;
  double sx = 0, sy = 0, sz = 0;
  for( int i = 0; i < samples; i++ ){
      _my_ICM.getAGMT();
      sx += _my_ICM.accX();
      sy += _my_ICM.accY();
      sz += _my_ICM.accZ();
      delay(2);
  }

  float mx = sx / float(samples);
  float my = sy / float(samples);
  float mz = sz / float(samples);

  // We want corrected to be (0, 0, +1000 mg)
  ACC_BIAS_X = 0.0 - mx;
  ACC_BIAS_Y = 0.0 - my;
  ACC_BIAS_Z = 1000.0 - mz;

  Serial.print("Callibration Done: ");
  Serial.print("ACC_BIAS_X = "); Serial.print(ACC_BIAS_X);
  Serial.print(" ACC_BIAS_Y = "); Serial.print(ACC_BIAS_Y);
  Serial.print(" ACC_BIAS_Z = "); Serial.println(ACC_BIAS_Z);
  delay(100);
}

void IMU::calibrate_gyroscope(int samples) {

  Serial.println("\n3.b) Callibrating Gyroscope:");

  GYR_BIAS_X = 0, GYR_BIAS_Y = 0, GYR_BIAS_Z = 0;
  double sx = 0, sy = 0, sz = 0;
  for( int i = 0; i < samples; i++ ){
      _my_ICM.getAGMT();
      sx += _my_ICM.gyrX();
      sy += _my_ICM.gyrY();
      sz += _my_ICM.gyrZ();
      delay(2);
  }

  float mx = sx / float(samples);
  float my = sy / float(samples);
  float mz = sz / float(samples);

  // We want corrected to be (0, 0, 0)
  GYR_BIAS_X = 0.0 - mx;
  GYR_BIAS_Y = 0.0 - my;
  GYR_BIAS_Z = 0.0 - mz;

  Serial.print("Callibration Done: ");
  Serial.print("GYR_BIAS_X = "); Serial.print(GYR_BIAS_X);
  Serial.print(" GYR_BIAS_Y = "); Serial.print(GYR_BIAS_Y);
  Serial.print(" GYR_BIAS_Z = "); Serial.println(GYR_BIAS_Z);
  delay(100);
}

void IMU::IMU_read(){
  
  if ( _my_ICM.dataReady() ){
    
    _my_ICM.getAGMT();      // The values are only updated when you call 'getAGMT'

    _acc_x = _my_ICM.accX() + ACC_BIAS_X;
    _acc_y = _my_ICM.accY() + ACC_BIAS_Y;
    _acc_z = _my_ICM.accZ() + ACC_BIAS_Z;

    _gyr_x = _my_ICM.gyrX() + GYR_BIAS_X; // * DEG_TO_RAD;  // minimize amount of arithemtic done on Arduino (leave it to Jetson)
    _gyr_y = _my_ICM.gyrY() + GYR_BIAS_Y; // * DEG_TO_RAD;
    _gyr_z = _my_ICM.gyrZ() + GYR_BIAS_Z; // * DEG_TO_RAD;

    _mag_x = _my_ICM.magX();
    _mag_y = _my_ICM.magY();
    _mag_z = _my_ICM.magZ();

    _temp = _my_ICM.temp();
  }
//  else Serial.printf("IMU Data not ready\n");
  
}

void IMU::IMU_read_quaternion(){

  icm_20948_DMP_data_t data;
  _my_ICM.readDMPdataFromFIFO(&data);

  if ( (_my_ICM.status == ICM_20948_Stat_Ok) || (_my_ICM.status == ICM_20948_Stat_FIFOMoreDataAvail) ){ // Was valid data available?
    if ( (data.header & DMP_header_bitmap_Quat9) > 0 ){ // We have asked for orientation data so we should receive Quat9
    
      // Q0 value is computed from this equation: Q0^2 + Q1^2 + Q2^2 + Q3^2 = 1.
      // In case of drift, the sum will not add to 1, therefore, quaternion data need to be corrected with right bias values.
      // The quaternion data is scaled by 2^30.

      // Scale Values to +/- 1
      _quat_x = (float) ( ((double)data.Quat9.Data.Q1) / IMU_QUAT_SCALE ); // Convert to double. Divide by 2^30
      _quat_y = (float) ( ((double)data.Quat9.Data.Q2) / IMU_QUAT_SCALE );
      _quat_z = (float) ( ((double)data.Quat9.Data.Q3) / IMU_QUAT_SCALE );

      // UNIX_EPOCH_OFFSET_US should be obtained from the jetson at setup/handshake time.
      _timestamp = micros(); // + UNIX_EPOCH_OFFSET_US; 
  
      // Make sure we do not Nan our W value
      float w = 1.0f - ( (_quat_x * _quat_x) + (_quat_y * _quat_y) + (_quat_z * _quat_z) );
      if ( w < 0.0f ) w = 0.0f;        
      if ( w > 1.0f ) w = 1.0f;      
      _quat_w = sqrt(w);
      
    }
  }
//  else Serial.printf("Quat Data not ready\n");
 
  if ( _my_ICM.status != ICM_20948_Stat_FIFOMoreDataAvail ) { delay(1); } // If more data is available then we should read it right away - and not delay

//  Serial.printf("Quat read");
}
