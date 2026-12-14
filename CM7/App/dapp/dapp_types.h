// Shared dapp globals and config types for C/C++ modules.
#pragma once
#ifndef DAPP_TYPES_H
#define DAPP_TYPES_H

#include "hbridge_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// nsm 250809 MAT and VEC to replace dspm::MAT
#define S_N_P   2
#define M_N_P   2

typedef struct {
    float mass;
    float fric;
    float k_spr;
    float f_EXT;
    float *A_MAT;
    float *B_MAT;
    float *x_VEC;
    float *x_dot_VEC;
} mLoad_config_t;

typedef struct {
    char   name[12];
    float  l;
    float  r;
    float  *I;
    float  *I_dot;
    float  *V;
    float  *VS;
#ifdef _DOUBLE_
    double dt;
#else
    float  dt;
#endif
    int    adc_chan;
    hb_config_t HB_config;
} inductor_config_t;

typedef struct {
    char  name[12];
    int   n_ph;
    int   n_slots;
    int   type;
    float r_airgap;
    float s_coupling;
#ifdef _ThreePhase_
    inductor_config_t ConfigCoil[3];
#else
    inductor_config_t ConfigCoil[2];
#endif
    float *L_MAT;
    float *R_MAT;
    float *I_VEC;
    float *I_dot_VEC;
    float *V_VEC;
    float *VS_VEC;
} phaseCoil_config_t;

typedef struct {
    phaseCoil_config_t *StatorConf;
    phaseCoil_config_t *MoverConf;
    mLoad_config_t     *MLoadConf;
    float c_coupling;

    float *L_S_MAT;
    float *R_S_MAT;
    float *I_S_VEC;
    float *I_S_dot_VEC;
    float *V_S_VEC;
    float *VS_S_VEC;

    float *L_M_MAT;
    float *R_M_MAT;
    float *I_M_VEC;
    float *I_M_dot_VEC;
    float *V_M_VEC;
    float *VS_M_VEC;

    float *M_MAT;
    float *F_MAT;
    float *LPM_I_SS_MAT;
    float *LPM_I_MM_MAT;
    float *LPM_I_SM_MAT;
    float *cmd_VEC;
} dapp_config_t;

extern int s_n_p;       // stator number of phases
extern int m_n_p;       // mover number of phases

extern float mass;
extern float fric;
extern float sprn;

extern float  cmd_pos;
extern float  cmd_vel;
extern float  dt;
extern float  freq_s;
extern float  freq_m;
extern float  P_pos;
extern float  P_vel;
extern float  ang_offset;  // mover offset phase angle
extern float  x_offset;    // mover mechanical offset 
extern float  PHASE ;

extern float V_Bat         ;  // float V_Bat = 16.;     // default battery voltage for HB
extern float R_airgap      ;  // airgap radius in meters
extern float l_stator      ;  // float l_stator = 0.007;
extern float r_stator      ;  // float r_stator = 1.11;
extern float s_coupling    ;  // float s_coupling = 0.9;
extern float HB_th_s       ;  // float HB_th_s = 0.0125; //0.0002;                                                                                    
extern float HB_P_s        ;  // float HB_P_s  = 0.9;
extern float HB_max_slope_s;  // float HB_max_slope_s = 0.5 * V_Bat/l_stator;  //was 0.1                                                                                     
extern float l_mover       ;  // float l_mover  = 0.007;
extern float r_mover       ;  // float r_mover  = 1.11;
extern float HB_th_m       ;  // float HB_th_m = 0.0125; //0.0002;                                                                                  
extern float HB_P_m        ;  // float HB_P_m  = 0.9;
extern float HB_max_slope_m;  // float HB_max_slope_m = 0.5 * V_Bat/l_mover;
extern float c_coupling    ;  // float c_coupling = 0.65;

extern float i_max_s;
extern float i_max_m;

extern float i_amp_s;
extern float i_amp_m;

extern float f_ext;     // external force

extern float dt_i;       // dt_i=1./dt,  for resolver task, can be different from control loop dt
extern float w_s;       //  = 2*M_PI*freq_s;    
extern float w_m;       //  = 2*M_PI*freq_m;

// extern float  HB_P;
// extern float  HB_th;

extern float  HB_P_s;      // stator HB_P
extern float  HB_th_s;     // stator HB_th

extern float  HB_P_m;
extern float  HB_th_m;     // stator HB_th

extern float l_stator;
extern float r_stator;

extern float l_mover;
extern float r_mover;

extern char ssid[16];
extern char pwd[16];


extern float A_MAT[2][2];
extern float B_MAT[2];
extern float x_VEC[2];
extern float x_dot_VEC[2];

extern float L_S_MAT[S_N_P][S_N_P];
extern float R_S_MAT[S_N_P][S_N_P];
extern float I_S_VEC[S_N_P];
extern float I_S_dot_VEC[S_N_P];
extern float V_S_VEC[S_N_P];

extern float L_M_MAT[M_N_P][M_N_P];
extern float R_M_MAT[M_N_P][M_N_P];
extern float I_M_VEC[M_N_P];
extern float I_M_dot_VEC[M_N_P];
extern float V_M_VEC[M_N_P];

extern float M_MAT[S_N_P][M_N_P];
extern float F_MAT[S_N_P][M_N_P];
extern float LPM_I_SS_MAT[S_N_P][M_N_P];
extern float LPM_I_MM_MAT[S_N_P][M_N_P];
extern float LPM_I_SM_MAT[S_N_P][M_N_P];
extern float cmd_VEC[2];

extern mLoad_config_t mLoad_conf;
extern phaseCoil_config_t stator_conf;
extern phaseCoil_config_t mover_conf;
extern dapp_config_t myDAPP_config;

// for resolver
extern float x_hat_s;
extern float x_hat_s_dot;
extern float x_hat_m;
extern float x_hat_m_dot;

// for adc conversion and bias
extern float adc_max_current;
extern float adc_zero_12bit;
extern float adc_gain_stator[2];
extern float adc_gain_mover [2];
extern float adc_stator[2]; 
extern float adc_mover [2];
extern float adc_stator_old[2];
extern float adc_mover_old[2];
extern float adc_bias_stator[2];
extern float adc_bias_mover [2];

#ifdef __cplusplus
}
#endif

#endif // DAPP_TYPES_H

