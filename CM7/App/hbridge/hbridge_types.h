#pragma once
#ifndef HBRIDGE_TYPES_H
#define HBRIDGE_TYPES_H

#include "dap_gpio.h"

//////////////////////////////////////////////////////////
typedef struct {
#ifdef _DOUBLE_
    double   P;
    double   I;
    double   D;
#else
    float    P;
    float    I;
    float    D;
#endif
    int     n_data;
} PID_config_t;

//////////////////////////////////////////////////////////
typedef struct {
  // uint8_t   state;     //
  float         V_B;       // battery or dc-link voltage
#ifdef _DOUBLE_
  double        dt;   // = 100 usec
  double        th;        // = max_slope * 0.05;  //threshold
  double        P; 
  double        max_slope;
#else
  float         dt;   // = 100 usec
  float         th;        // = max_slope * 0.05;  //threshold
  float         P; 
  float         max_slope;
#endif
  int adc_chan;  //current sensor adc input at esp32s3 controller
  // adc_channel_t adc_chan;  //current sensor adc input at esp32s3 controller
  gpio_num_t gpio_l;       //left  side gpio 
  gpio_num_t gpio_r;       //right side gpio
} hb_config_t;

#endif // HBRIDGE_TYPES_H
