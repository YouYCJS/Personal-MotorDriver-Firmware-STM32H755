#pragma once
#ifndef _PHASE_H_
#define _PHASE_H_

#ifdef __cplusplus

extern "C"
{
#endif

// wrapper for multi-phase signal genetator for 2 phase and 3 phase
// two phase signal voltages or currents

/// @brief two phase vector 90 degrees apart cosine and sine rotating ccw
/// 
typedef struct {
        float c;
        float s;
} phase2_t;


// three phase signal voltages or currents rotating ccw

/// @brief three phase vector 60 degrees apart
typedef struct {
        float u;
        float v;
        float w;
} phase3_t;

union Phase_t {
        phase2_t ph2;
        phase3_t ph3;
};

/// @brief  initializes look-up table for phase vector 2 or 3 phases
/// @param  
// void Init_SinCosTable(void);

// linear interpolation for cos and sin
// float COS(float angle);
// float SIN(float angle);

// for computing phase signal use get_phase2 or get_phase3
float wrap_angle_0_2pi(float angle);
float wrap_angle_pm_pi(float angle);
phase2_t get_phase2_wrapped(float angle);
phase2_t get_phase2(float angle);
phase3_t get_phase3_wrapped(float angle);
phase3_t get_phase3(float angle);

// for testing 
void test_phase2_(int dir);
void test_phase3_(int dir);


#ifdef __cplusplus
}
#endif

#endif // _PHASE_H_
