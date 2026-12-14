#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"

#include "adc_dma_main.h"
#include "hbridge.hpp"

//////////////////////////////////////////////////////////
// tstNames::tstNames()                        { x=0; y=0; }
// tstNames::tstNames(int a, int b)            { x=a; y=b; } 
// tstNames::tstNames(int a, int b, char * id) { strcpy(name, id); x=a; y=b;}
// tstNames::~tstNames()                       {}
// int tstNames::sum(void)                     { return x+y;}
//////////////////////////////////////////////////////////

/// @brief dLine for delay line
/// @param x signal to delay in n_delay time steps
/// @return returns previos signal delayed by n_delay
float dLine::v(float x) {
    float val = this->s_data[this->r_idx];
    this->s_data[(this->r_idx + this->n_delay) % this->n_data] = x;
    this->r_idx = (this->r_idx+ 1) % this->n_data;
    return val;
  }

dLine::dLine (void)
{
    this->n_data = 4;
    this->mask   = this->n_data - 1;
    this->r_idx  = 0;
    this->s_data = new float[this->n_data];
    for (int k=0; k<n_data; k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("dLn: ", " allocate(%i)", this->n_data);
}
dLine::dLine (int nData, int nDelay)
{
    this->n_data = nData;
    this->mask   = nData - 1;
    this->r_idx  = 0;
    this->s_data = new float[this->n_data];
    for (int k=0; k<n_data; k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("dLn: ", " allocate(%i)", this->n_data);
}

dLine::dLine(int nData, int nDelay, char * id) {
    // name   = id;
    strcpy(name, id);
    this->n_data = nData;
    this->mask   = nData - 1;
    this->r_idx  = 0;
    this->s_data = new float[this->n_data];
    for (int k=0; k<n_data; k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("dLn: ", "%s allocate(%i)",  id, this->n_data);
}

dLine::~dLine(void) {
    delete[] this->s_data;
    ESP_LOGI("dLn: ", "deallocate(%i)", this->n_data);
}


//////////////////////////////////////////////////////////
/// @brief running average and variance of 2^n (128) samples
/// @param computes moving average and variance 
/// @return 
float mAvg::avg(float x) 
{
    this->sum  =  this->sum  + x   - this->s_data[this->idx];
    this->sum2 =  this->sum2 + x*x - this->s_data[this->idx] * this->s_data[this->idx];
    
    this->s_data[this->idx] = x;
    // this->idx = (this->idx + 1) & this->mask;   // modulo 128
    this->idx = (this->idx + 1) % this->n_data;    // modulo n_data
    return this->sum/this->n_data;
    // return (this->sum) >> (this->mask);
    }

// computes running vaiance of self.n_data(128) previus data sequence
float mAvg::sigma2(void) {
    return this->sum2/this->n_data - (this->sum/this->n_data) * (this->sum/this->n_data);
}

mAvg::mAvg()
{
    this->n_data = 64;
    this->mask   = this->n_data-1;
    s_data = new float[this->n_data];
    for (int k=0; k < (this->n_data); k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("mAvg: ", "constructor 0,  allocate(%i)", n_data);
}

mAvg::mAvg(int nData) 
{
    this->n_data = nData;
    this->mask   = nData - 1;
    s_data = new float[this->n_data];
    for (int k=0; k < (this->n_data); k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("mAvg: constructor 1", "  allocate(%i)", n_data);
}

mAvg::mAvg(int nData, char * id) 
{
    // name   = id;
    strcpy(name, id);
    n_data = nData;
    mask   = nData - 1;
    s_data = new float[this->n_data];
    for (int k=0; k < (this->n_data); k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGI("mAvg: ", " %s constructor 2,  allocate(%i)", name, n_data);
}

mAvg::~mAvg(void)
{
    delete[] s_data;
    ESP_LOGI("mAvg: ", "deallocate(%i)", n_data);
}

//////////////////////////////////////////////////////////
//  computes iir filter average of x  y[k+1] = alpha * x + (1-alpha)* y[k] 
iir::iir(void)
{
    // name = "iir:";
    alpha = 0.095;
    beta  = 0.105;

    y  = 0.0;
    s2 = 0.0;
    ESP_LOGI("iir: ", " constructor 0  (preset),  alpha %f,    beta %f ",  alpha, beta);
}

iir::iir(float alpha, float beta)  //, char * id) 
{
    this->alpha = alpha;
    this->beta  = beta;

    y     = 0.0;
    s2    = 0.0;
    ESP_LOGI("iir: ", "constructor 1,   alpha %f,    beta %f ",  alpha, beta);
}

iir::iir(float alpha, float beta, char * id) 
{
    // name =  id;
    strcpy(name, id);
    this->alpha = alpha;
    this->beta  = beta;
    y     = 0.0;
    s2    = 0.0;
    ESP_LOGI("iir: ", " constructor 2 (id %s),   alpha %f,    beta %f ", name, this->alpha, this->beta);
}

iir::~iir(void) 
{
    ESP_LOGI("iir: ", "deactivated");
}

float iir::avg(float x) 
{
    this->y    = this->alpha * x                         + (1.- this->alpha) * this->y;
    this->s2   = this->beta  * (x- this->y)*(x- this->y) + (1.- this->beta)  * this->s2;

    // ESP_LOGI("****iir: ", "x  %f, this->y %f, this->alpha %f, this->beta %f", x, this->y, this->alpha, this->beta) ;
    return this->y;
}

float iir::sigma2(void) { return this->s2; }

/////////////////////////////////////////////////////////
// typedef struct {
//     float   P;
//     float   I;
//     float   D;
//     int  n_data;
// } PID_config_t;

void PID::set_PID(PID_config_t * p)
{
    this->P      = p->P;
    this->I      = p->I;
    this->D      = p->D;
    this->n_data = p->n_data;

    this->sum    = 0.0;
    this->dif    = 0.0;
    this->mask   = this->n_data-1;
#ifdef _DOUBLE_
    this->s_data = new double[this->n_data];
#else
    this->s_data = new float[this->n_data];
#endif
    for (int k=0; k < (this->n_data); k++) {
        s_data[k] = 0.0;
    }
    ESP_LOGD(__func__, "  allocate(%i)", n_data);
}

float PID::v(float err) 
{
    float d   = err-this->s_data[(this->idx + this->mask) % this->n_data];  // one sample before
    
    this->sum = this->sum + err - this->s_data[this->idx];
    this->s_data[this->idx] = err;
    this->idx = (this->idx + 1) % this->n_data;   // modulo (idx, n_data)

    return this->P*err + this->I*this->sum + this->D*d;
}
double PID::v(double err) 
{
    double d   = err-this->s_data[(this->idx + this->mask) % this->n_data];  // one sample before
    
    this->sum = this->sum + err - this->s_data[this->idx];
    this->s_data[this->idx] = err;
    this->idx = (this->idx + 1) % this->n_data;   // modulo (idx, n_data)

    return this->P*err + this->I*this->sum + this->D*d;
}
PID::PID()
{
    PID_config_t PID_conf = { .P =  0.9, .I =  0.1,  .D =  0.0, .n_data = 8, };
    PID::set_PID(&PID_conf);
    ESP_LOGD("PID: ", "cnstrctr 0  allocate(%i)", n_data);
}

PID::PID(PID_config_t * p)
{
    PID::set_PID(p);
    ESP_LOGD("PID: ", "cnstrctr 1  allocate(%i)", n_data);
}

PID::PID(PID_config_t * p, char * id)
{
    // this->name = id;
    strcpy(this->name, id);
    PID::set_PID(p);
    ESP_LOGD("PID: ", "cnstrctr 1 %s allocate(%i)", name, n_data);
}


#ifdef _DOUBLE_
PID::PID(double P, double I, double D, int nData) 
{
    PID_config_t PID_conf = { .P =  P, .I = I,  .D = D, .n_data = nData, };
    PID::set_PID(&PID_conf);
    ESP_LOGD("PID: ", "cnstrctr 1a  allocate(%i)", n_data);
}

PID::PID(double P, double I, double D, int nData, char * id) 
{
    // this->name = id;
    strcpy(this->name, id);
    PID_config_t PID_conf = { .P =  P, .I = I,  .D = D, .n_data = nData, };
    PID::set_PID(&PID_conf);
    ESP_LOGD("PID: ", "cnstrctr 2a  allocate(%i)", n_data);
}
#else

PID::PID(float P, float I, float D, int nData) 
{
    PID_config_t PID_conf = { .P =  P, .I = I,  .D = D, .n_data = nData, };
    PID::set_PID(&PID_conf);
    ESP_LOGD("PID: ", "cnstrctr 1a  allocate(%i)", n_data);
}

PID::PID(float P, float I, float D, int nData, char * id) 
{
    // this->name = id;
    strcpy(this->name, id);
    PID_config_t PID_conf = { .P =  P, .I = I,  .D = D, .n_data = nData, };
    PID::set_PID(&PID_conf);
    ESP_LOGD("PID: ", "cnstrctr 2a  allocate(%i)", n_data);
}
#endif


PID::~PID() 
{
    delete[] this->s_data;
    ESP_LOGI("PID: ", " deallocate(%i)", n_data);
} 

/////////////////////////////////////////////////////////
// soft_  slow down signal rise or fall by changing gain from 0 to 1 in n_step
// this is used for graceful current change
void soft_::init_soft_(int n_step)
{
    this->n_step   = n_step;

#ifdef _DOUBLE_
    this->gain_tbl = new double[this->n_step];
#else
    this->gain_tbl = new float[this->n_step];
#endif
    float del      = 4.0/this->n_step;
    // erf(x)  -2<x<2  -> -1 <erf < 1
    for (int k=0; k < (this->n_step); k++) {
        gain_tbl[k] = 0.5* (erf(-2.0 + k*del)+1.0);
    }
    this->n_idx = 0;
}

soft_::soft_()
{
    soft_::init_soft_(16);  // default 16 entries
    ESP_LOGI("soft_", "constructor 0");
}


soft_::~soft_()
{
    delete[] this->gain_tbl;
    ESP_LOGI("soft_", "destructor");
}

soft_::soft_(int n_step)
{
    this->init_soft_(n_step);  // default 16 entries
    ESP_LOGI("soft_", "set_soft %i", n_step);
    ESP_LOGI("soft_", "constructor 1  %i", this->n_step);
}

soft_::soft_(int n_step, char * id)
{
    // this->name = id;
    strcpy(this->name, id);
    this->init_soft_(n_step);  // default 16 entries
    ESP_LOGI("soft_", "constructor 2  %i", this->n_step);
}

void soft_::reset()  // force soft start
{
    this->n_idx = 0;
    ESP_LOGI(__func__, " %s n_idx=%i", name, n_idx);
}

// gain rises 0 to 1 in n steps
float soft_::rise(float val)
{
    if (this->n_idx >= this->n_step) { return val; }   //gain = 1
    else { 
        // this->n_idx +=1; 
        // post increment index
        return  gain_tbl[(this->n_idx)++]*val;
    }
}

// gain falls from 1 to 0 in n steps
float soft_::fall(float val)
{
    if (this->n_idx >= this->n_step) { return 0.0; }   //gain = 1
    else { 
            // n_idx -=1; 
        // pre increment index
        return  gain_tbl[this->n_step - (++this->n_idx)]*val;  //post 
    }
}

//////////////////////////////////////////////////////////
void HBridge::set_hb(hb_config_t * p)
{
    // this->name    = p->id;
    this->V_B     = p->V_B;
    this->dt      = p->dt;
    this->P       = p->P;
    this->I       = 0.0;
    this->D       = 0.0;
    this->th      = p->th;
    this->max_slope = p->max_slope; //->V_B/0.0005;  // 0.5 mh inductor

    this->n_er    = 8; //p->n_er;
    this->mask_er = this->n_er-1;
    this->idx_er  = 0;
    // this->er_data = new float[this->n_er];
    for (int k=0; k<n_er; k++) {
        er_data[k] = 0.0;
    }
    this->n_v     = 16; //p->n_v;
    this->mask_v  = this->n_v - 1;
    this->idx_v   = 0;
    // this->v_data  = new float[this->n_v];
    for (int k=0; k<n_v; k++) {
        v_data[k] = 0.0;
    }
    this->VS      = 0.0;
    this->state   = 0;
    this->slope   = 0.0;
    this->sum_er  = 0.0;
    this->v_old   = 0.0;
    this->hV_old  = 0.0;
    this->hV_dot  = 0.0;
    this->I_max=100; 
    this->isActive = false;

    // ESP_LOGI(__func__, "   er_data allocate(%i),   v_data allocate(%i)", n_er, n_v);
    ESP_LOGI(__func__, " V_B %f, P %f, th %f, dt %f", V_B, P, th, dt);
}

HBridge::HBridge()
{
    this->n_er = 8;
    this->n_v  =32;
    this->V_B  =48.0;
    this->P    =0.0;
    this->I    =0.0;
    this->D    =0.0;
    this->v_old=0.0;
    this->hV_old=0.0;
    this->state=0;
    this->slope=0.0;
    this->VS   =0.0;
    this->th   =0.05;
    this->I_max=100; 
    this->isActive = false;
    this->max_slope = 0.025; //this->V_B/0.0005;  // 0.5 mh inductor

    this->mask_er = this->n_er-1;
    this->idx_er  = 0;
#ifdef _DOUBLE_
    this->er_data = new double[n_er];
    this->v_data  = new double[n_v];
#else
    this->er_data = new float[n_er];
    this->v_data  = new float[n_v];

#endif
    for (int k=0; k<n_er; k++) {
        er_data[k] = 0.0;
    }
    this->sum_er  = 0.0;

    // this->n_v     = nV;
    this->mask_v  = this->n_v - 1;
    this->idx_v   = 0;
    for (int k=0; k<n_v; k++) {
        v_data[k] = 0.0;
    }
    this->sum_v  = 0.0;

    ESP_LOGI("HBrdg: ", "constructor 0,  er_data allocate(%i),   v_data allocate(%i)", n_er, n_v);
}

HBridge::HBridge(hb_config_t * p)
{
    // if (this->er_data == NULL) {this->er_data = new float[n_er];}
    // if (this->v_data  == NULL) {this->v_data  = new float[n_v]; }
#ifdef _DOUBLE_
    this->er_data = new double[n_er];
    this->v_data  = new double[n_v]; 
#else
    this->er_data = new float[n_er];
    this->v_data  = new float[n_v]; 
#endif
    HBridge::set_hb(p);
    ESP_LOGI("HBrdg: ", "constructor 1.  er_data allocate(%i),   v_data allocate(%i)", n_er, n_v);
}

HBridge::HBridge(hb_config_t * p, char * id)
{
    // this->name    = id;
    strcpy(this->name, id);
    // if (this->er_data == NULL) {this->er_data = new float[n_er];}
    // if (this->v_data  == NULL) {this->v_data  = new float[n_v]; }
#ifdef _DOUBLE_
    this->er_data = new double[n_er];
    this->v_data  = new double[n_v]; 
#else
    this->er_data = new float[n_er];
    this->v_data  = new float[n_v]; 
#endif
    HBridge::set_hb(p);
    ESP_LOGI("HBrdg: ", "cnstrctr 2,  id %s  er_data allocate(%i),   v_data allocate(%i)", name, n_er, n_v);
}
HBridge::~HBridge()
{
    delete[] this->er_data;
    delete[] this->v_data;
    ESP_LOGI("HBrdg: ", "destructor,  er_data deallocate(%i),   v_data deallocate(%i)", n_er, n_v);
}

/*
    Sets HB Switches based on the  reference (I_ref) and present Hbridge value hV
    P, I control
        hV-v is within the threshold ie th>=(hV-v)>=-th, zero voltage is maintained
        hV-v is below  the threshold ie (hV-v)<-th,  + max voltage 
        hV-v is above  the threshold ie (hV-v)> th,  - max voltage                        
*/

// mode 0,   sets all gpio   states 0   VS = 0.0
// mode 3,   sets all gpio   states 0   VS = 0.0
// mode 1,   sets all gpio   states 1   VS = V_B
// mode 2,   sets all gpio   states 2   VS = -V_B
// this can be used to calibrate parameters
// mode 0 to all HB to calibrate current sensor bias
// mode 1 to a coil in dc 
// max_slope  ~ V_B/L   change rate of current  due to V = L di/dt 
// v_ref is reference current to control...
uint8_t HBridge::setSW_I_cal(float v_ref, uint8_t mode) { //, float hV) {
    state = mode & 0x3;
    switch(state){
        case 0: VS = 0;   break;   //lower sw on
        case 1: VS = V_B; break;
        case 2: VS =-V_B; break;
        case 3: VS = 0;   break;   //upper sw on
    }
    return state;
}


// open loop HB control
// reference is compared with internal buffer
// v_ref:  reference current value
uint8_t HBridge::setSW_I(float v_ref) { 

    float hV = hV_old + slope*dt; 
    float err = hV - v_ref;  // d   =  hV - v

    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float cntl = P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    sum_v = sum_v + v_ref - v_data[idx_v];
    v_data[idx_v] = v_ref;
    idx_v = (idx_v + 1) & mask_v;

    float d_ref = v_ref - v_old;
    if  (d_ref>0.0) {     // positive slope
        if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
        else if (cntl< -th) { slope = max_slope;  VS =  V_B; state = 1; };
        
        // #if (hV >  v_max) : self.VS = -self.VB  # over current
        // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    }
    else if (d_ref<0.0) {      // negative slope
        if      (cntl<= th) { slope = 0;          VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

        //     if hV < -self.v_max:    self.VS = self.VB # over current
        //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
        }
    else { // d_ref==0
        if      (cntl<=-th) { slope = max_slope;  VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = 0;          VS =  0.0; state = 0; }
    }

    v_old = v_ref;
    hV_old = hV;
    // ESP_LOGI("HB_0: ", "v_ref: %f,  hV: %f, d_ref: %f, slope: %f, cntl: %f,  VS: %f ", v_ref, hV, d_ref, slope, cntl, VS);
    return state;
}

// feedback HB control
// reference is compared with adc measured
// v_ref reference current v_HB current of target current
uint8_t HBridge::setSW_I(float v_ref, float v_HB) 
{ 
    // float err = v_HB - v_ref;  // d   =  hV - v
    float err = v_HB+slope*dt - v_ref;  // d   =  hV - v changed 250731
    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float  cntl= P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    // sum_v = sum_v + v_ref - v_data[idx_v];
    // v_data[idx_v] = v_ref;
    // idx_v = (idx_v + 1) & mask_v;

    float d_ref = v_ref - v_old;
    if  (d_ref>0.0) {     // positive slope
        if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
        else if (cntl< -th) { slope = max_slope;  VS =  V_B; state = 1; };
        
        // #if (hV >  v_max) : self.VS = -self.VB  # over current
        // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    }
    else if (d_ref<0.0) {      // negative slope
        if      (cntl<= th) { slope = 0;          VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

        //     if hV < -self.v_max:    self.VS = self.VB # over current
        //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
        }
    else { // d_ref==0
        if      (cntl<=-th) { slope = max_slope;  VS =  0.0; state = 0;  }  
        else if (cntl>  th) { slope = 0;          VS =  0.0; state = 0; }
    }

    v_old = v_ref;
    hV_old = v_HB;
    // ESP_LOGI("HB_1", "v_ref, v_HB, cntl, VS:,  %f,      %f,      %f,      %f", v_ref, v_HB,  cntl, VS);
    return state;
}

// new version 250903 nsm
// set slope externally, use di/dt
uint8_t HBridge::setSW_I_v1(float v_ref, float v_HB, float dv_ref_dt) 
{ 
    // float err = v_HB - v_ref;  // d   =  hV - v
    float err = v_HB + dv_ref_dt*dt - v_ref;  // d   =  hV - v changed 250731
    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float  cntl= P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    // sum_v = sum_v + v_ref - v_data[idx_v];
    // v_data[idx_v] = v_ref;
    // idx_v = (idx_v + 1) & mask_v;

    slope = dv_ref_dt;
    if (v_HB>0) { // present I>0
        if (v_ref>v_HB)                     { VS =  V_B; state=1; }  // inject (+) current v_ref>0
        else  {
            if ((v_ref<v_HB) and (v_ref>0)) { VS =  0.;  state=0; }  
            if (v_ref<0)                    { VS = -V_B; state=2; }  // inject (-) current
        } 
    }

    if (v_HB<0) { // present I>0
        if ((v_ref>v_HB) and (v_ref<0))     { VS =  0.;  state=0; }  // free wheeling}
        else  {
            if (v_ref<v_HB)                 { VS = -V_B; state=2; }  // inject (-) current   v_ref<0
            if (v_ref>0)                    { VS =  V_B; state=1; }  // inject + current
        } 
    }

    if (v_HB ==0) {
        if (v_ref>0)                         { VS =  V_B; state=1; }
        if (v_ref<0)                         { VS = -V_B; state=2; }
        if (v_ref==0)                        { VS =  0;   state=0; }
    }


    // float d_ref = v_ref - v_old;
    // if  (d_ref>0.0) {     // positive slope
    //     if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
    //     else if (cntl< -th) { slope = max_slope;  VS =  V_B; state = 1; };
        
    //     // #if (hV >  v_max) : self.VS = -self.VB  # over current
    //     // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    // }
    // else if (d_ref<0.0) {      // negative slope
    //     if      (cntl<= th) { slope = 0;          VS =  0.0; state = 0; }  
    //     else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

    //     //     if hV < -self.v_max:    self.VS = self.VB # over current
    //     //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
    //     }
    // else { // d_ref==0
    //     if      (cntl<=-th) { slope = max_slope;  VS =  0.0; state = 0;  }  
    //     else if (cntl>  th) { slope = 0;          VS =  0.0; state = 0; }
    // }

    v_old = v_ref;
    hV_old = v_HB;
    // ESP_LOGI("HB_1", "v_ref, v_HB, cntl, VS:,  %f,      %f,      %f,      %f", v_ref, v_HB,  cntl, VS);
    return state;
}

// nsm 250731

uint8_t HBridge::setSW_I(float v_ref, float *v) 
{ 
    float err =   *v - v_ref;  // d   =  hV - v
    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float  cntl= P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    // sum_v = sum_v + v_ref - v_data[idx_v];
    // v_data[idx_v] = v_ref;
    // idx_v = (idx_v + 1) & mask_v;

    float d_ref = v_ref - v_old;   // to determine the reference slope
    if  (d_ref>0.0) {     // positive slope, current rising
        if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
        else if (cntl< -th) { slope = max_slope;  VS =  V_B; state = 1; };
        
        // #if (hV >  v_max) : self.VS = -self.VB  # over current
        // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    }
    else if (d_ref<0.0) {      // negative slope
        if      (cntl<= th) { slope = 0;          VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

        //     if hV < -self.v_max:    self.VS = self.VB # over current
        //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
        }
    else { // d_ref==0
        if      (cntl<=-th) { slope = max_slope;  VS =  0.0; state = 0;  }  
        else if (cntl>  th) { slope = 0;          VS =  0.0; state = 0; }
    }

    v_old = v_ref;
    hV_old = *v;
    // ESP_LOGI("HB_1", "v_ref, v_HB, cntl, VS:,  %f,      %f,      %f,      %f", v_ref, v_HB,  cntl, VS);
    return state;
}
// reference is compared with adc measured
// I_ref reference *I and *dIdt model behavior
// reflecting coupled inductors
uint8_t HBridge::setSW_I(float v_ref, float *v, float *dvdt) 
{ 
    float err =   (*v+ (*dvdt)*dt) - v_ref;  // d   =  hV - v
    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float  cntl= P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    // sum_v = sum_v + v_ref - v_data[idx_v];
    // v_data[idx_v] = v_ref;
    // idx_v = (idx_v + 1) & mask_v;

    float d_ref = v_ref - v_old;   // to determine the reference slope
    if  (d_ref>0.0) {     // positive slope, current rising
        if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
        else if (cntl< -th) { slope = max_slope;  VS =  V_B; state = 1; };
        
        // #if (hV >  v_max) : self.VS = -self.VB  # over current
        // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    }
    else if (d_ref<0.0) {      // negative slope
        if      (cntl<= th) { slope = 0;          VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

        //     if hV < -self.v_max:    self.VS = self.VB # over current
        //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
        }
    else { // d_ref==0
        if      (cntl<=-th) { slope = max_slope;  VS =  0.0; state = 0;  }  
        else if (cntl>  th) { slope = 0;          VS =  0.0; state = 0; }
    }

    v_old = v_ref;
    hV_old = *v;
    // ESP_LOGI("HB_1", "v_ref, v_HB, cntl, VS:,  %f,      %f,      %f,      %f", v_ref, v_HB,  cntl, VS);
    return state;
}

// nsm 250901
// V_ref is used to select Left (V_ref>0) or Right (V_ref<0)
uint8_t HBridge::setSW_I(float i_ref, float i, float didt, float V_Ref) 

{ 
    float err =   (i+ (didt)*dt) - i_ref;  // d   =  hV - v
    // # error difference
    float edif=  err - er_data[idx_er]; 
    sum_er = sum_er + edif ;
    er_data[idx_er] = err;
    idx_er = (idx_er + 1) & mask_er;

    float  cntl= P*err + I*sum_er + D*edif;

    // # compute running sum of self.VS
    // sum_v = sum_v + v_ref - v_data[idx_v];
    // v_data[idx_v] = v_ref;
    // idx_v = (idx_v + 1) & mask_v;

    float d_ref = i_ref - v_old;   // to determine the reference slope
    if  (V_Ref>0.0) {           // positive voltage 
        if      (cntl>=-th) { slope = 0;          VS =  0.0; state = 0; } //state=3??
        else if (cntl< th)  { slope = max_slope;  VS =  V_B; state = 1; };
        
        // #if (hV >  v_max) : self.VS = -self.VB  # over current
        // # if hV > v + 2.5*self.th: self.VS = -self.VB  # over current
    }
    else if (V_Ref<0.0) {      // negative voltage
        if      (cntl<=-th) { slope = 0;          VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = -max_slope; VS = -V_B; state = 2; }

        //     if hV < -self.v_max:    self.VS = self.VB # over current
        //     # if hV < -(v + 2.5*self.th): self.VS = self.VB
        }
    else { // V_Ref == 0
        if      (cntl<=-th) { slope = 0.0;  VS =  0.0; state = 0; }  
        else if (cntl>  th) { slope = 0.0;  VS =  0.0; state = 0; }
    }

    v_old = i_ref;
    hV_old = i;
    // ESP_LOGI("HB_1", "v_ref, v_HB, cntl, VS:,  %f,      %f,      %f,      %f", v_ref, v_HB,  cntl, VS);
    return state;
}

// nsm 250824  calculates duty rate for pwm   mw_HB_pwm
float HBridge::setVcmd(float v_cmd)
{
    float duty = 0.0f;
    float vb = fabsf(V_B);

    duty = fabsf(v_cmd) / vb;
    

   if (v_cmd > 0.0f) {
        
        slope = max_slope * duty;
        VS = vb * duty;
        state = 1;
    } else {
        
        slope = -max_slope * duty;
        VS = - vb * duty;
        state = 2;
    }

    v_old = VS;
    return duty;
}

float HBridge::setDuty(float v_ref)
{
    return setVcmd(v_ref);
}
