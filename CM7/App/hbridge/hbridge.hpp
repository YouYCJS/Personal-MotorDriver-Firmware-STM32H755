#pragma once
#ifndef _HBRIDGE_H_
#define _HBRIDGE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"

#include "driver/gpio.h"
#include "driver/dedic_gpio.h"

// #include "adc_dma_main.h"
#include "dap_gpio.h"

#include "hbridge_types.h"

//////////////////////////////////////////////////////////
// class tstNames {
// class tstNames {
//   public: 
//     char  name[12];   int x;  int y;
//   public:
//     tstNames();
//     tstNames(int a, int b);
//     tstNames(int a, int b, char * id);
//     ~tstNames();
//     int sum();
// };

//////////////////////////////////////////////////////////

class dLine {
  // private:
  public:
    char   name[12];
    int    n_data = 4;
    int    mask   = n_data -1;
    int    n_delay = 1;
    float* s_data;
    int    r_idx = 0;
  public:
    dLine (void);
    dLine (int nData, int nDelay);
    dLine (int nData, int nDelay, char * id);
    ~dLine(void);
    float v(float x);
  };



//////////////////////////////////////////////////////////
// infinite impulser response low pass filter / averager
class iir {
  // private:
  public:
    char  name[12];
    float alpha;  // average  filter coefficient
    float beta;   // variance filter coefficient
    float y   ;  //= 0.0; // the average
    float s2   ;  //= 0.0;
  public:
    iir(void);
    iir(float alpha, float beta); //, char * id);
    iir(float alpha, float beta, char * id);
    ~iir(void);
    float avg(float x);
    float sigma2(void);
};

//////////////////////////////////////////////////////////
class mAvg {
  public:
  // private:
    char  name[12];
    int    n_data;  // = 128;
    int    mask;    //   = n_data -1;
    float* s_data; //[128]; //n_data] = {0.0};
    float sum  = 0.0;
    float sum2 = 0.0;
    int   idx = 0;
  public:
    mAvg();
    mAvg(int nData);
    mAvg(int nData, char * id);
    ~mAvg(void);
    float avg(float x);
    float sigma2(void);
};


// slow down rise/fall of a signal starting gain of 0 to gain 1 to n_steps
// typedef struct {
//   float   n_step;
// } soft_config_t;

class soft_ {
  public:
    char  name[12];
    int n_step;      // start gain = 0   after n_step  gain = 1.0
    float  * gain_tbl;   // table storage of gain
    int n_mask;      //
    int n_idx;       // n_idx = 0 at the start, each call in creases n_idx, when it reach n_mask gain = 1
  public:

    soft_();
    soft_(int n_step);
    soft_(int n_step, char * id);
    ~soft_();

    void init_soft_(int n_step);
    float rise(float val);
    float fall(float val);
    void  reset();
};

/////////////////////////////////////////////////////////
// typedef struct {
// #ifdef _DOUBLE_
//     double   P;
//     double   I;
//     double   D;
// #else
//     float    P;
//     float    I;
//     float    D;
// #endif
//     int     n_data;
// } PID_config_t;

class PID {
  public:
    char  name[12];

    int     n_data = 32;
    int     mask   = 31;
    int     idx    = 0;
    float I_max;    // max current
    float I_min;

    float c_max;
    float c_min;
  // private:
  #ifdef _DOUBLE_
    double P = 1.0;
    double I = 0.0;
    double D = 0.0;
    double cntl;

    double dif;

    double * s_data;
    double  sum    = 0.0;  
#else
    float P = 1.0;
    float I = 0.0;
    float D = 0.0;
    float cntl;
               //
    float dif;
               //
    float * s_data;
    float  sum    = 0.0;  
#endif


  public: 
    void set_PID(PID_config_t * p);

    PID();
    PID(PID_config_t * p);
    PID(PID_config_t * p, char * id);
    PID(float P, float I, float D, int n_data);
    PID(float P, float I, float D, int n_data, char * id);

    PID(double P, double I, double D, int n_data);
    PID(double P, double I, double D, int n_data, char * id);

    ~PID(void);
    float  v(float err);
    double v(double err);
};

//////////////////////////////////////////////////////////
// typedef struct {
//   // uint8_t   state;     //
//   float         V_B;       // battery or dc-link voltage
// #ifdef _DOUBLE_
//   double        dt;   // = 100 usec
//   double        th;        // = max_slope * 0.05;  //threshold
//   double        P; 
//   double        max_slope;
// #else
//   float         dt;   // = 100 usec
//   float         th;        // = max_slope * 0.05;  //threshold
//   float         P; 
//   float         max_slope;
// #endif
//   int adc_chan;  //current sensor adc input at esp32s3 controller
//   // adc_channel_t adc_chan;  //current sensor adc input at esp32s3 controller
//   gpio_num_t gpio_l;       //left  side gpio 
//   gpio_num_t gpio_r;       //right side gpio
// } hb_config_t;

class HBridge {
  public:
    char    name[12];         //= "HBridge";
    uint8_t state;            // used by gpio_bundle to set gpio
    float   V_B;              // battery or dc-link voltage
    bool    isActive = false;
    float   I_max;
    float   VS;               // voltage set by H bridge +V_B or -V_B
                              // VS=V_B, state=1 

    int    n_er = 8;
    int    idx_er  = 0;
    int    mask_er = n_er-1;  
   
    int    n_v = 16;           // voltage storage buffer
    int    sum_v  = 0;
    int    idx_v  = 0;
    int    mask_v = n_v-1;
#ifdef _DOUBLE_
    double   slope  = 0.0;
    double   dt     = 1.e-4;  //100.0;  // 100uses pwm period
    double   max_slope;
    double   th     = 0.05;   //threshold
                              // P I D control param
    double P;
    double I;
    double D;
                              // error storage buffer
    double  *er_data;
    double  sum_er  = 0.0;

    double* v_data;

    double   t_old  = 0.0;
    double   v_old  = 0.0;
    double   hV_old = 0.0;
    double   hV_dot = 0.0;
#else
    float   slope  = 0.0;
    float   dt;   //  = 1.e-4;  //100.0;  // 100uses pwm period
    float   max_slope;
    float   th     = 0.015;   //threshold
    float P;                 // P I D control param
    float I;
    float D;
    float  *er_data;         // error storage buffer
    float  sum_er  = 0.0;
    float* v_data;
    float   t_old  = 0.0;
    float   v_old  = 0.0;
    float   hV_old = 0.0;
    float   hV_dot = 0.0;
    float v_sat = 0.0;
#endif
  public:
    // HBridge();                 constructor
    void set_hb(hb_config_t * p);
    HBridge();
    HBridge(hb_config_t * p);
    HBridge(hb_config_t * p, char * id);

    // HBridge();                 destructor
    ~HBridge();   


    // open loop HBridge             
    uint8_t setSW_I(float v_ref); 
    // open loop HBridge with target simulation 
    uint8_t setSW_I(float v_ref, float v_HB);
    // uint8_t setSW_I_v1(float v_ref, float v_HB);
    uint8_t setSW_I_v1(float v_ref, float v_HB, float dv_ref_dt); 

    // 250730 for coupled inductors 
    uint8_t setSW_I(float v_ref, float *v);
    uint8_t setSW_I(float v_ref, float *v, float *dvdt);
    uint8_t setSW_I(float i_ref, float i, float didt, float V_Ref);

    // Hbridge set to state, 0, 3 set V to 0 1 sets to V_B 2 sets to -V_B
    // can be used for calibration and to verify proper workings of phase winding           
    uint8_t setSW_I_cal(float v_ref, uint8_t mode);

    // Maps a commanded average leg voltage to duty/state/VS.
    float setVcmd(float v_cmd);

    // Legacy alias retained for existing call sites.
    float setDuty(float v_ref);

}; // class


#ifdef __cplusplus
}
#endif


#endif //_HBRIDGE_H_
