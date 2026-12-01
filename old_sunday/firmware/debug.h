#pragma once

#define DEBUG

#ifdef DEBUG
  #define DEBUG_PRINT(a)  Serial.print(a)
  #define DEBUG_PRINTL(a) Serial.println(a)
#else
  #define DEBUG_PRINT(a)
  #define DEBUG_PRINTL(a)
#endif