// copyright 2019-2025 m-waves

#pragma once
#ifndef _DAPP_H_
#define _DAPP_H_

#include "hbridge_types.h"
#include "hbridge.hpp"

#ifdef __cplusplus
extern "C"
{
#endif

// #include <stdexcept>
// #include <string.h>
// #include "mat.h"
// #include "esp_log.h"

// #include "dsp_platform.h"
// #include "dsps_math.h"
// #include "dspm_matrix.h"
#include <math.h>
// #include <cmath>
#include <inttypes.h>

// #include "hbridge.h"
// #include "hbridge.hpp"
// #include "hbridgeWrapper.h"
///
//////////////////////////////////////////////////////////////////////////////////
typedef struct {
    float mass;
    float fric;
    float k_spr;

    float f_EXT;          // external force

    float * A_MAT;        // state transition matrix
    float * B_MAT;
    float * x_VEC;        // states [vel, pos]
    float * x_dot_VEC;    // states [acc, pos]

} mLoad_config_t;

// mechanical  load matrix   dot x  = A*x + B*f
class mLoad {
  public:
    char  name[12];
    // private:
    // Motion parameters
    float mass;       // load mass
    float fric;       // load friction
    float k_spr;      // load spring constant  for motor usually 0,  >0 for damper 

    float* f_EXT;     // external force
    float* f_EM;      // EM force f_EM = 1/2 I.T * F(x) * I
#ifdef _DOUBLE_
    double* dt;        // time step set
#else
    float* dt;        // time step set
#endif //_DOUBLE_

    //  x_ dot = A x + B f

    float  * A_MAT;         // state transition matrix
    float  * B_MAT;
    float  * x_VEC;         //states [vel, pos]
    float  * x_dot_VEC;     //states [acc, pos]


  public:
    // void set_mLoad(dspm::Mat* A, dspm::Mat* B, mLoad_config_t * p);
    void set_mLoad(mLoad_config_t * p);
    void set_mLoad(mLoad_config_t * p, char * id);  // p sets the object
    void get_mLoad(mLoad_config_t * p, char * id);  //gets the copy of this mLoad  

    // // void set_state(dspm::Mat * x, dspm::Mat * x_dot, float acc, float vel, float pos);
    // void set_state(float acc, float vel, float pos);
    // // void update_x_dot(dspm::Mat* A, dspm::Mat* B,  dspm::Mat* x_dot,  dspm::Mat* x, float* force);
    // void update_x_dot(float* force);
    // void update_x_dot();


    // void update_x(dspm::Mat* A, dspm::Mat* B,  dspm::Mat* x_dot,  dspm::Mat* x, float* force);
    // void update_x();

    // void init_mat(dspm::Mat * m, int rows, int cols);

    // void set_stateVec(dspm::Mat* x, dspm::Mat* x_dot, float acc, float vel, float pos);
    void set_stateVec(float acc, float vel, float pos);
    // dspm::Mat * get_stateVec(void);

    // returns vel, pos in column vector
    // update dxdt
    // void init_x_dot(dspm::Mat* x_dot_);
    // void get_x(dspm::Mat* x);
    // void get_x_dot (dspm::Mat* x_dot_);  

    mLoad();
    mLoad(mLoad_config_t * p);
    mLoad(mLoad_config_t * p, char * id);

    ~mLoad();

};   //class mLoad

//////////////////////////////////////////////////////////////////////////////////
typedef struct {
    char   name[12];
    float  l;      // inductance
    float  r;      // resistance
    float  *I;     // current
    float  *I_dot; // di/dt
    float  *V;     // voltage across terminal (Left-right)
    float  *VS;    // DC-Link voltage source
#ifdef _DOUBLE_
    double dt;     // time increment
#else
    float  dt;     // time increment
#endif

    int    adc_chan;
    hb_config_t  HB_config;
} inductor_config_t;

// inductor is assumed to be connected to a Hbridge 
class inductor {
  public:
    char   name[12];
    float  l; // inductance
    float  r; // resistance
    float *I; // current
    float *I_dot; // dI/dt
    float *V; // voltage across the inductor
#ifdef _DOUBLE_
    double  dt;
#else
    float  dt;
#endif
    int   adc_chan;
    uint32_t   I_adc;  // set by dma
    hb_config_t HB_config;
    HBridge HB;

  // private:
    float  l_inv;
    float  *VS;     // voltage across the inductor 
    float  *I_old;  // previous current
    float  *IS_old;
#ifdef _DOUBLE_
    double  dt_i;
#else
    float  dt_i;
#endif
    float * set_VS();  // function pointer for voltage source
  public:
    float v(float *IS);
    float update_I  (float *VS);
    float get_I_dot (float *VS);

    inductor();
#ifdef _DOUBLE_
    inductor(float l, float r, double dt, char * id);
#else
    inductor(float l, float r, float dt, char * id);
#endif
    inductor(inductor_config_t * p);
    inductor(inductor_config_t * p, char * id);
    void set_inductor( inductor_config_t * p);
    void get_inductor( inductor_config_t * p);
    // void init_IVec(dspm::Mat* I, dspm::Mat* I_dot);


    ~inductor();      
}; // class inductor

//////////////////////////////////////////////////////////////////////////////////
typedef struct {
    char    name[12];
    int     n_ph;        // number of phases
    int     n_slots;     // number of slots
    int     type;
    float   r_airgap;
    float   s_coupling;
#ifdef _ThreePhase_
    inductor_config_t ConfigCoil[3];
#else
    inductor_config_t ConfigCoil[2];
#endif

    float*  L_MAT;
    float*  R_MAT;
    float*  I_VEC;
    float*  I_dot_VEC;
    float*  V_VEC;
    float*  VS_VEC;
} phaseCoil_config_t;

class phaseCoil {
  public:
    char      name[12];
    int       n_ph;
    int       n_slots;
    int       wiresPerSlot;  //
    int       n_pp;       // number of pole pairs
    int       type;
    float     s_coupling;
    float     r_airgap;   // r_airgap;
    float     slotLength; // slotLength;
    float     k;          // wave_number = 2 pi/lambda

    #ifdef _ThreePhase_
    inductor_config_t  ConfigCoil[3]; // array pointer with 2 or 3 coils
    inductor  coil[3];      // n_ph 
    #else
    inductor_config_t  ConfigCoil[2]; // array pointer with 2 or 3 coils
    inductor  coil[2];      // n_ph 
    #endif // _ThreePhase_

    // dspm::Mat*  R   ; //(n_ph, n_ph);  // R resisance   matrix  diagonal
    // dspm::Mat*  L   ; //(n_ph, n_ph);  // L inductance  matrix  symmetric
    // dspm::Mat*  I    ; //(n_x, 1);     // current vector  poly-phase current (A0, B0, A1, B1) or (U0,V0,W0, U1,V1,W1)
    // dspm::Mat*  I_dot; //(n_x, 1);     // dI/dt   vector
    // dspm::Mat*  I_ref;
    // dspm::Mat*  V    ; //(n_x, 1);     //= dspm::Mat V(n_x, 1);       // voltage vector
    // dspm::Mat*  VS   ;                 // DC_link voltage = B_Bat
    // dspm::Mat*  IS;                    // current source
    // dspm::Mat*  IS_dot;                // dIS/dt

    float*  R_MAT   ; //(n_ph, n_ph);  // R resisance   matrix  diagonal
    float*  L_MAT   ; //(n_ph, n_ph);  // L inductance  matrix  symmetric
    float*  I_VEC    ; //(n_x, 1);     // current vector  poly-phase current (A0, B0, A1, B1) or (U0,V0,W0, U1,V1,W1)
    float*  I_dot_VEC; //(n_x, 1);     // dI/dt   vector
    float*  I_ref_VEC;
    float*  V_VEC    ; //(n_x, 1);     //= dspm::Mat V(n_x, 1);       // voltage vector
    float*  VS_VEC   ;                 // DC_link voltage = B_Bat
    float*  IS_VEC;                    // current source
    float*  IS_dot_VEC;                // dIS/dt

  public:
    void set_phaseCoil(phaseCoil_config_t * p);
    void set_phaseCoil(phaseCoil_config_t * p, char * id);
    // void set_phaseCoil(dspm::Mat* L, dspm::Mat* R, phaseCoil_config_t * p);

    void get_phaseCoil(phaseCoil_config_t * p);
    void get_phaseCoil(phaseCoil_config_t * p, char * id);


    phaseCoil();                        // default coil setting
    phaseCoil(phaseCoil_config_t * p);
    phaseCoil(phaseCoil_config_t * p, char * id);

    void init_stateVec();
    // void init_stateVec(dspm::Mat* I, dspm::Mat* I_dot);
    // void init_IVec(dspm::Mat* I, dspm::Mat* I_dot);
    // dspm::Mat * update_I_dot(dspm::Mat V_S);
    // void set_ISVec(dspm::Mat* IS, dspm::Mat* IS_dot);

    ~phaseCoil();

    // void init_L_R_MAT(float l_self_0, float l_leak_0, float ms, float mc, float resistance);
    // void update_y_dot();
}; // class phaseCoil

//////////////////////////////////////////////////////////////////////////////////
typedef struct {
    phaseCoil_config_t * StatorConf;
    phaseCoil_config_t * MoverConf;
    mLoad_config_t     * MLoadConf;
    float                c_coupling;

    float*  L_S_MAT;
    float*  R_S_MAT;
    float*  I_S_VEC;
    float*  I_S_dot_VEC;
    float*  V_S_VEC;
    float*  VS_S_VEC;

    float*  L_M_MAT;
    float*  R_M_MAT;
    float*  I_M_VEC;
    float*  I_M_dot_VEC;
    float*  V_M_VEC;
    float*  VS_M_VEC;

    float*  M_MAT;
    float*  F_MAT;
    float*  LPM_I_SS_MAT;
    float*  LPM_I_MM_MAT;
    float*  LPM_I_SM_MAT;
    float*  cmd_VEC;
} dapp_config_t;

class dapp {
    public:
        char          name[12];
        // int           s_n_p;    // number of phases
        // int           m_n_p;
        float         c_coupling;  
        float         m_c;      // stator mover max mutual inductance  m_c =c_coupling * sqrt ( l_s* l_c )
        float         m_c_i;    // 1./m_c
        float         k;        // wave number  2 pi /length of magnetic period,  period = 2 * pi * r_airgap / n_pp
        float         k_i;        // wave number  2 pi /length of magnetic period,  period = 2 * pi * r_airgap / n_pp

        float         k_m_c;    // k * m_c
        float         k_m_c_i;  // 1./k_m_c
#ifdef _DOUBLE_
        double         dt;       // 100 us
        double         dt_i;     // 1./dt
        double         ang_s;
        double         freq_s;
        double         ang_m;
        double         freq_m;
        double         w_s;
        double         w_m;
        double         delta_s;
        double         delta_m;
#else
        float          dt;       // 100 us
        float          dt_i;     // 1./dt
        float          ang_s;
        float          freq_s;
        float          ang_m;
        float          freq_m;
        float          w_s;
        float          w_m;
        float          delta_s;
        float          delta_m;
#endif
    // private:
        phaseCoil  stator;  //0 for stator 1 for rotor
        phaseCoil  mover;
        mLoad      mload;  

        // dspm::Mat*  M;  // mutual inductance ptr
        // dspm::Mat*  F;  // force matrix  
        // dspm::Mat*  FEM; // EM force scalar (1x1) matrix
        // dspm::Mat*  cmd; // 2x1 col vector 
        // dspm::Mat*  cmd_dot; // time derivative of cmd
        // defines  the inverse of (L+M)  =   [L_S,  M_SR]
        //                                    [M_RS,  L_R]
        // dspm::Mat*  LPM_I_SS; // diagonal with a_s
        // dspm::Mat*  LPM_I_MM; // diagonal with a_m
        // dspm::Mat*  LPM_I_SM; // rotational with mag b and angle kx

        float*  L_S_MAT;
        float*  R_S_MAT;
        float*  I_S_VEC;         //[S_N_P]; // current vector  poly-phase current (A0, B0, A1, B1) or (U0,V0,W0, U1,V1,W1)
        float*  I_S_dot_VEC;     //[S_N_P]; // dI/dt   vector
        float*  I_S_old_VEC;     //[S_N_P]; // 
        float*  I_S_dot_old_VEC; //[S_N_P]; // 
        float*  V_S_VEC;         //[S_N_P]; // voltage at the coil (LFET rel to RIGHT)
        float*  VS_S_VEC;        //[S_N_P];      

        float*  L_M_MAT;
        float*  R_M_MAT;
        float*  I_M_VEC;         //[S_N_P]; // current vector  poly-phase current (A0, B0, A1, B1) or (U0,V0,W0, U1,V1,W1)
        float*  I_M_dot_VEC;     //[S_N_P]; // dI/dt   vector
        float*  I_M_old_VEC;     //[S_N_P]; // 
        float*  I_M_dot_old_VEC; //[S_N_P]; // 
        float*  V_M_VEC;         //[S_N_P]; // voltage at the coil (LFET rel to RIGHT)
        float*  VS_M_VEC;          

        float*  M_MAT;    // M_SM(x)
        float*  F_MAT;    // F_SM(x)
        float*  LPM_I_SS_MAT;
        float*  LPM_I_MM_MAT;
        float*  LPM_I_SM_MAT;
        float*  cmd_vec;

    // private
            
        float     r_s;   // stator resistance
        float     r_m;
        float     l_s;   // stator inductance
        float     l_m;

        float     D;    // matrix determinant
        float     D_i;  // 1./D
        float     a_s;  // LPM_I_SS parameter, LPM_I_SS diagonal 
        float     a_m;  // LPM_I_MM parameter, LPM_I_MM diagonal 
        float     b;    // LPM_I_SM parameter

    public:

        void init_DAPP(dapp_config_t * p);

        dapp();
        dapp(dapp_config_t * p);
        dapp(dapp_config_t * p, char * id);
        ~dapp();

        // void update_mat     (float x, dspm::Mat* M, dspm::Mat* F, dspm::Mat* LPM_I_SM);
        // void update_mat     (void);   // global vaiables dspm::Mat* M, dspm::Mat* F, dspm::Mat* x);    
        void update_MAT     (void);      // global vaiables M_MAT, F_MAT, LPMI_SM_MAT;    

        // float f_EM          (void);

        // void update_Ivec    (void * ctx_state);
        // void solve_I        (void * ctx_state);   // given current states currents, current slope, mech-state, votages vectors
        // void update_Ivec_dot(void * ctx_state);   // update stator I_dot and mover I_dot
        // void get_Ivec       (void *  ctx_state);  // get the next currents and mech-states
        // void set_ISvec      (void *  ctx_state);
        // void update_Vvec    (void *  ctx_state);
        // void set_VSvec      (void *  ctx_state);
        // void set_cmdVec     (void *  ctx_state);
        // update M and F
        // void udpate_dapp    (void *  ctx_state);
}; // class dapp

#ifdef __cplusplus
}
#endif

#endif // _DAPP_H_