// hbridgeWrapper.h
#pragma once

#include <stdint.h>
#include "hbridge_types.h"

#ifdef __cplusplus
extern "C" {
#endif



// Opaque pointer to C++ object
typedef void* dLineHandle;
typedef void* mAvgHandle;
typedef void* iirHandle;
typedef void* PIDHandle;
typedef void* soft_Handle;
typedef void* HBridgeHandle;

// C-friendly aliases for config pointers used by wrapped C++ APIs.
typedef PID_config_t* PIDConfigHandle;
typedef hb_config_t* HBConfigHandle;
typedef char* hbridgeString;

// dLine wrappers
dLineHandle dLine_create(void);
dLineHandle dLine_create_with_params(int nData, int nDelay);
dLineHandle dLine_create_with_params_id(int nData, int nDelay, hbridgeString id);
void dLine_destroy(dLineHandle obj);
float dLine_v(dLineHandle obj, float x);

// mAvg wrappers
mAvgHandle mAvg_create(void);
mAvgHandle mAvg_create_with_size(int nData);
mAvgHandle mAvg_create_with_size_id(int nData, hbridgeString id);
void mAvg_destroy(mAvgHandle obj);
float mAvg_avg(mAvgHandle obj, float x);
float mAvg_sigma2(mAvgHandle obj);

// iir wrappers
iirHandle iir_create(void);
iirHandle iir_create_with_params(float alpha, float beta);
iirHandle iir_create_with_params_id(float alpha, float beta, hbridgeString id);
void iir_destroy(iirHandle obj);
float iir_avg(iirHandle obj, float x);
float iir_sigma2(iirHandle obj);

// soft_ wrappers
soft_Handle soft_create(void);
soft_Handle soft_create_with_steps(int n_step);
soft_Handle soft_create_with_steps_id(int n_step, hbridgeString id);
void soft_destroy(soft_Handle obj);
void soft_init(soft_Handle obj, int n_step);
float soft_rise(soft_Handle obj, float val);
float soft_fall(soft_Handle obj, float val);
void soft_reset(soft_Handle obj);

// PID wrappers
PIDHandle PID_create(void);
PIDHandle PID_create_with_config(PIDConfigHandle cfg);
PIDHandle PID_create_with_config_id(PIDConfigHandle cfg, hbridgeString id);
PIDHandle PID_create_with_params(float p, float i, float d, int n_data);
PIDHandle PID_create_with_params_id(float p, float i, float d, int n_data, hbridgeString id);
void PID_destroy(PIDHandle obj);
void PID_set(PIDHandle obj, PIDConfigHandle cfg);
float PID_v(PIDHandle obj, float err);

// HBridge wrappers
HBridgeHandle HBridge_create(void);
HBridgeHandle HBridge_create_with_config(HBConfigHandle cfg);
HBridgeHandle HBridge_create_with_config_id(HBConfigHandle cfg, hbridgeString id);
void HBridge_destroy(HBridgeHandle obj);
void HBridge_set(HBridgeHandle obj, HBConfigHandle cfg);
uint8_t HBridge_setSW_I(HBridgeHandle obj, float v_ref);
uint8_t HBridge_setSW_I_vh(HBridgeHandle obj, float v_ref, float v_hb);
uint8_t HBridge_setSW_I_vh_dv(HBridgeHandle obj, float v_ref, float v_hb, float dv_ref_dt);
uint8_t HBridge_setSW_I_vec(HBridgeHandle obj, float v_ref, float* v);
uint8_t HBridge_setSW_I_vec_dvdt(HBridgeHandle obj, float v_ref, float* v, float* dvdt);
uint8_t HBridge_setSW_I_i(HBridgeHandle obj, float i_ref, float i, float didt, float v_ref);
uint8_t HBridge_setSW_I_cal(HBridgeHandle obj, float v_ref, uint8_t mode);
float HBridge_setVcmd(HBridgeHandle obj, float v_cmd);
float HBridge_setDuty(HBridgeHandle obj, float v_ref);
uint8_t HBridge_get_state(HBridgeHandle obj);
float HBridge_get_vs(HBridgeHandle obj);


#ifdef __cplusplus
}
#endif
