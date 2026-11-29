#include "ISR.h"

ISR_data steer_data;
ISR_data esc_data;

void servo_init(servo_pins *servo, int min_pw, int max_pw, int init_pw){

  pinMode(servo->rcv_pin, INPUT);
  servo->servo_obj.attach(servo->ctrl_pin, min_pw, max_pw);
  delay(100); // Allow time for servo to initialize
  servo->servo_obj.writeMicroseconds(init_pw);
}

void isr_vars_init(ISR_data *var, int cur, int prev, int init_pw){

  var->cur_sig = cur;
  var->prev_sig = prev;
  var->pw = init_pw;
}

void IRAM_ATTR steer_isr() {
  
  steer_data.cur_sig = digitalRead(steer_servo.rcv_pin);
  
  if(steer_data.cur_sig == 1 && steer_data.prev_sig == 0){                        // Find rising edge
    steer_data.start_time = micros();
  }
  else if(steer_data.cur_sig == 0 && steer_data.prev_sig == 1){                   // Find falling edge to calc 
    steer_data.pw = micros() - steer_data.start_time;                             // Calc servo pulse width
  }

  steer_data.prev_sig = steer_data.cur_sig;

}

void IRAM_ATTR esc_isr() {

  esc_data.cur_sig = digitalRead(esc_servo.rcv_pin);
  
  if(esc_data.cur_sig == 1 && esc_data.prev_sig == 0){                        // Find rising edge
    esc_data.start_time = micros();
  }
  else if(esc_data.cur_sig == 0 && esc_data.prev_sig == 1){                   // Find falling edge to calc 
    esc_data.pw = micros() - esc_data.start_time;                             // Calc servo pulse width
  }

  esc_data.prev_sig = esc_data.cur_sig;

}

// Exponential Moving Average
void calculate_EMA(uint16_t new_pw, int *pw_ave, int *run_ave, float smooth_factor, uint16_t *ave_count, uint16_t ave_count_max){

  if(*ave_count < ave_count_max){
    *pw_ave = *pw_ave + new_pw;

    if(*ave_count == ave_count_max - 1) *pw_ave /= ave_count_max;
    *ave_count = *ave_count + 1;
  }
  else if(*ave_count == ave_count_max){
    *run_ave = *run_ave * smooth_factor + (*pw_ave) * (1 - smooth_factor);
    *ave_count = 0;     // Reset
    *pw_ave = 0;        // Reset
  }
}

// Cumulative Moving Average
int calculate_CMA(uint16_t *prev_ave, uint16_t new_val, uint16_t *count, uint16_t max_count, uint16_t min_count){
   
  if(*count < max_count) *count = *count + 1;
  if(*count >= max_count) *count = min_count;
  float new_ave = (*prev_ave * (*count - 1) + new_val) / (float)(*count);

  *prev_ave = new_ave;

  return new_ave;
}

// Write a line to USB serial WITHOUT ever blocking.
// On the Nano ESP32, Serial is native USB (TinyUSB CDC). If the PC stops
// reading (monitor paused, text selected in a Windows terminal, PC busy) the
// USB TX buffer fills and Serial.print() waits in a loop *forever* until there
// is room. That is what freezes loop(). Here we just drop the line instead.
// Returns true if the line was sent.
bool serial_write_nonblocking(const char *line, size_t len)
{
  if (!Serial) return false;                          // no monitor connected
  if (Serial.availableForWrite() < (int)len) return false; // no room -> skip
  Serial.write((const uint8_t *)line, len);
  return true;
}

void print_selected_data(
  bool print_quat, float *quat,
  bool print_accel, float *acc,
  bool print_gyro, float *gyr,
  bool print_magn, float *mag,
  bool print_steer_throttle, int steer, int throttle,
  bool print_wheel, uint32_t wheel_count, float wheel_rpm, float wheel_speed, float wheel_dist,
  bool print_timestamp, unsigned long timestamp
)
{
  // Build the whole line in RAM first, then send it in one non-blocking write.
  char buf[256];
  size_t n = 0;
  const size_t cap = sizeof(buf);

  // Append helper: adds ", " between fields and never overflows buf
  #define APPEND(...) do { \
      if (n < cap) { \
        int w = snprintf(buf + n, cap - n, __VA_ARGS__); \
        if (w > 0) n += ((size_t)w < cap - n) ? (size_t)w : (cap - n - 1); \
      } \
    } while (0)
  #define SEP() do { if (n > 0) APPEND(", "); } while (0)

  if (print_quat)  for (int i = 0; i < 4; i++) { SEP(); APPEND("%.6f", quat[i]); }
  if (print_accel) for (int i = 0; i < 3; i++) { SEP(); APPEND("%.6f", acc[i]); }
  if (print_gyro)  for (int i = 0; i < 3; i++) { SEP(); APPEND("%.6f", gyr[i]); }
  if (print_magn)  for (int i = 0; i < 3; i++) { SEP(); APPEND("%.6f", mag[i]); }

  if (print_steer_throttle) { SEP(); APPEND("%d, %d", steer, throttle); }

  // Wheel Encoder: count, RPM, speed (m/s), distance (m)
  if (print_wheel) {
    SEP();
    APPEND("%lu pulse count, %.2f rpm, %.3f m/s, %.4f distance",
           (unsigned long)wheel_count, wheel_rpm, wheel_speed, wheel_dist);
  }

  if (print_timestamp) { SEP(); APPEND("%lu", timestamp); }

  #undef SEP
  #undef APPEND

  if (n == 0) return;                 // nothing selected
  if (n > cap - 3) n = cap - 3;       // leave room for "\r\n"
  buf[n++] = '\r';
  buf[n++] = '\n';
  serial_write_nonblocking(buf, n);
}
