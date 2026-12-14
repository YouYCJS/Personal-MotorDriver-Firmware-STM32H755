#pragma once
#ifndef DAPPEM_GLOBAL_H
#define DAPPEM_GLOBAL_H

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "dapp_types.h"
#include "dappWrapper.h"
#include "hbridgeWrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DAPPEM_TIMER_USEC 200
#define DAPPEM_HB_STATE_BUF_SIZE 32
#define DAPPEM_DATA_SAMPLES 32
#define DAPPEM_PWM_MAX_DUTY 8191U
#define DAPPEM_RESOLVER_I_SRC_MODEL 0
#define DAPPEM_RESOLVER_I_SRC_ADC   1

typedef struct {
    float x[2];
    float I_ref[4];
    float I_[4];
    float VS[4];
    float V_tld[4];
    float resolver[2];
} dapp_data_t;

typedef struct {
    int n_samples;
    int r_idx;
    int w_idx;
    dapp_data_t dap_samples[DAPPEM_DATA_SAMPLES];
} dapp_data_16_t;

typedef struct {
    float pos;
    float vel;
} dapp_resolver_sample_t;

typedef struct {
    int n_samples;
    int r_idx;
    int w_idx;
    dapp_resolver_sample_t samples[DAPPEM_DATA_SAMPLES];
} dapp_resolver_data_t;

typedef struct {
    float adc_stator[2];
    float adc_mover[2];
    float adc_stator_old[2];
    float adc_mover_old[2];
    float vs_s[2];
    float vs_m[2];
    uint32_t cycle_id;
} dapp_resolver_snapshot_t;

typedef struct {
    float k;
    float k_i;
    float m_c;
    float m_c_i;
    float k_m_c;
    float k_m_c_i;
    float r_s;
    float r_m;
    float l_s;
    float l_m;
    float D;
    float D_i;
    float a_s;
    float a_m;
    float b;
    float f_max;
} dappem_model_t;

typedef struct {
    PIDHandle pid_pos;
    PIDHandle pid_vel;
    soft_Handle soft_stator;
    soft_Handle soft_mover;
    iirHandle ph_avg_s[S_N_P];
    iirHandle ph_avg_m[M_N_P];
    iirHandle p_avg_s[S_N_P];
    iirHandle p_avg_m[M_N_P];
    mAvgHandle x_avg_s;
    mAvgHandle x_avg_m;
    HBridgeHandle hb_stator[S_N_P];
    HBridgeHandle hb_mover[M_N_P];
} dappem_runtime_t;

extern dappem_model_t g_dappem_model;
extern dappem_runtime_t g_dappem_runtime;

extern dappHandle myDAPP;

extern SemaphoreHandle_t console_mutex;
extern SemaphoreHandle_t data_rdy_sem;
extern SemaphoreHandle_t control_mutex;

extern int hb_loop_count;
extern int cntl_run_sum;
extern int cntl_max_dif;
extern int k_tics;
extern int hb_buf_wptr;
extern int resolver_i_src;

extern bool INIT;
extern float ON;
extern float OFF;
extern float IDLE;
extern char *ENCODER;

extern float I_pos;
extern float I_vel;
extern float p_cntl;
extern float v_cntl;
extern float p_err;
extern float v_err;
extern float x_sensor;
extern float x_dot_sensor;
extern float am;
extern float v_ang;
extern float phase_cntl;
extern float Phase_;
extern float PHASE;
extern float ang_s;
extern float ang_m;
extern float delta_s;
extern float delta_m;
extern float i_max_s;
extern float i_max_m;
extern float i_amp_s;
extern float i_amp_m;
extern float amp_s;
extern float amp_m;
extern float f_max;
extern float f_EM;
extern float f_EM_;

extern float gamma_;
extern float x_hat_s_old;
extern float x_hat_m_old;
extern float I_S_old_VEC[S_N_P];
extern float I_S_dot_old_VEC[S_N_P];
extern float I_M_old_VEC[M_N_P];
extern float I_M_dot_old_VEC[M_N_P];
extern float I_S_ref_VEC[S_N_P];
extern float I_S_ref_dot_VEC[S_N_P];
extern float I_S_ref_old_VEC[S_N_P];
extern float I_M_ref_VEC[M_N_P];
extern float I_M_ref_dot_VEC[M_N_P];
extern float I_M_ref_old_VEC[M_N_P];
extern float VS_S_VEC[S_N_P];
extern float VS_S_prev_VEC[S_N_P];
extern float VS_M_VEC[M_N_P];
extern float VS_M_prev_VEC[M_N_P];
extern float Phi_SS_VEC[S_N_P];
extern float Phi_MM_VEC[M_N_P];
extern float Phi_SM_VEC[S_N_P];
extern float Phi_MS_VEC[M_N_P];
extern uint8_t HB_state[DAPPEM_HB_STATE_BUF_SIZE];
extern float VS_B[DAPPEM_HB_STATE_BUF_SIZE][4];
extern int16_t adc_sim_stator[S_N_P];
extern int16_t adc_sim_mover[M_N_P];
extern dapp_data_16_t DAPP_DATA;
extern dapp_resolver_data_t DAPP_RESOLVER_DATA;

extern void *pDappConf;
extern void *pStatorConf;
extern void *pMoverConf;
extern void *pMLoadConf;

void c_lock(int wait_ticks);
void c_unlock(void);
void dappem_recompute_model(void);
void set_PID_controller(void);
void set_cmds(void);
void set_params(void);
void dappem_restart(void);
void dappem_reset(void);
void dappem_state_x(char *buffer);
void dappem_state_i(char *buffer);
void get_dapp_conf(void *pD, void *p);
void get_mLoad_conf(void *pD, void *p);
void get_stator_conf(void *pD, void *p);
void get_mover_conf(void *pD, void *p);
void init_dappem(void);
void Matrix_verification(void);
void pack_data(void *p);
void dapp_mat_update(void);
void dappem_update_cycle_adc_snapshot(const float measured_packed[4]);
void dappem_publish_resolver_snapshot(uint32_t cycle_id);
bool dappem_take_resolver_snapshot(dapp_resolver_snapshot_t *out_snapshot);
void dappem_reset_resolver_snapshot_queue(void);
void dappem_reset_resolver_pipeline(void);
void dappem_append_resolver_estimate(float pos, float vel);
int dappem_take_resolver_estimate_batch(dapp_resolver_sample_t *out_samples, int max_samples);
void dapp_solve_rk1(void);
void dapp_solve_rk2_m0(void);
void dapp_solve_rk2_m1(void);
void dapp_solve_process(void *p);
bool resolver_task(void);
void resolver_task_(void);
void LEDC_HB_task(void);
void sim_adc(void);
void sim_motion(void);

#ifdef __cplusplus
}
#endif

#endif
