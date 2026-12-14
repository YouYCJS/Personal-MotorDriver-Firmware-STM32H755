#include "dappem_global.h"

#include <math.h>
#include <stdint.h>

#include "phase.h"

static uint32_t s_resolver_last_cycle_id = 0;
static int s_resolver_last_i_src = -1;
static float resolver_unwrap(float prev_cont, float curr_wrapped, float period)
{
    float delta = curr_wrapped - prev_cont;

    if (fabsf(period) < 1.0e-9f) {
        return curr_wrapped;
    }

    delta -= roundf(delta / period) * period;
    return prev_cont + delta;
}

static float resolver_inv(float v)
{
    return (fabsf(v) < 1.0e-9f) ? 0.0f : (1.0f / v);
}

static void resolver_update_pair(
    const float vs_tild[2],
    const float drive[2],
    iirHandle avg0,
    iirHandle avg1,
    mAvgHandle x_avg,
    float *x_hat_prev_cont,
    bool use_open_loop_dot,
    float *x_hat,
    float *x_hat_dot)
{
    float p = vs_tild[0] * drive[0] + vs_tild[1] * drive[1];
    float q = -vs_tild[0] * drive[1] + vs_tild[1] * drive[0];
    float ph_avg = iir_avg(avg0, p);
    float qh_avg = iir_avg(avg1, q);
    float x_hat_wrapped = atan2f(qh_avg, -ph_avg) * g_dappem_model.k_i;
    float x_hat_raw = x_hat_wrapped;
    float x_period = 2.0f * 3.1415926535f * g_dappem_model.k_i;
    float k_ang;
    float amp2;
    phase2_t k_ph;

    if (x_hat_prev_cont != NULL) {
        if (s_resolver_last_cycle_id == 0U) {
            *x_hat_prev_cont = x_hat_wrapped;
        } else {
            *x_hat_prev_cont = resolver_unwrap(*x_hat_prev_cont, x_hat_wrapped, x_period);
        }
        x_hat_raw = *x_hat_prev_cont;
    }

    *x_hat = mAvg_avg(x_avg, x_hat_raw);

    k_ang = g_dappem_model.k * (*x_hat);
    k_ph = get_phase2(k_ang);
    amp2 = drive[0] * drive[0] + drive[1] * drive[1];
    if (use_open_loop_dot) {
        *x_hat_dot = w_m * g_dappem_model.k_i -
                     (ph_avg * k_ph.c + qh_avg * k_ph.s) * g_dappem_model.k_m_c_i * resolver_inv(amp2);
    } else {
        *x_hat_dot = w_m * g_dappem_model.k_i -
                     (ph_avg * k_ph.s + qh_avg * k_ph.c) * g_dappem_model.k_m_c_i * resolver_inv(amp2);
    }
}

static void resolver_run_snapshot(const dapp_resolver_snapshot_t *snapshot)
{
    float v_s_tild[2];
    float v_m_tild[2];

    v_s_tild[0] = snapshot->vs_s[0] - g_dappem_model.r_s * snapshot->adc_stator[0] -
                  g_dappem_model.l_s * (snapshot->adc_stator[0] - snapshot->adc_stator_old[0]) * dt_i;
    v_s_tild[1] = snapshot->vs_s[1] - g_dappem_model.r_s * snapshot->adc_stator[1] -
                  g_dappem_model.l_s * (snapshot->adc_stator[1] - snapshot->adc_stator_old[1]) * dt_i;
    resolver_update_pair(v_s_tild, snapshot->adc_mover, g_dappem_runtime.ph_avg_s[0], g_dappem_runtime.ph_avg_s[1],
        g_dappem_runtime.x_avg_s, &x_hat_s_old, false, &x_hat_s, &x_hat_s_dot);

    v_m_tild[0] = snapshot->vs_m[0] - g_dappem_model.r_m * snapshot->adc_mover[0] -
                  g_dappem_model.l_m * (snapshot->adc_mover[0] - snapshot->adc_mover_old[0]) * dt_i;
    v_m_tild[1] = snapshot->vs_m[1] - g_dappem_model.r_m * snapshot->adc_mover[1] -
                  g_dappem_model.l_m * (snapshot->adc_mover[1] - snapshot->adc_mover_old[1]) * dt_i;
    resolver_update_pair(v_m_tild, snapshot->adc_stator, g_dappem_runtime.ph_avg_m[0], g_dappem_runtime.ph_avg_m[1],
        g_dappem_runtime.x_avg_m, &x_hat_m_old, false, &x_hat_m, &x_hat_m_dot);
}

bool resolver_task(void)
{
    dapp_resolver_snapshot_t snapshot = {0};
    float x_hat = 0.0f;
    float x_hat_dot_raw = 0.0f;

    if (s_resolver_last_i_src != resolver_i_src) {
        x_hat_s = 0.0f;
        x_hat_s_dot = 0.0f;
        x_hat_m = 0.0f;
        x_hat_m_dot = 0.0f;
        x_hat_s_old = 0.0f;
        x_hat_m_old = 0.0f;
        s_resolver_last_cycle_id = 0U;
        s_resolver_last_i_src = resolver_i_src;
    }

    if (!dappem_take_resolver_snapshot(&snapshot)) {
        return false;
    }

    if ((s_resolver_last_cycle_id != 0U) && (snapshot.cycle_id <= s_resolver_last_cycle_id)) {
        x_hat_s_old = 0.0f;
        x_hat_m_old = 0.0f;
        s_resolver_last_cycle_id = 0U;
    }

    resolver_run_snapshot(&snapshot);
    x_hat = 0.5f * (x_hat_s - x_hat_m);
    x_hat_dot_raw = x_hat_m_dot - x_hat_s_dot;
    dappem_append_resolver_estimate(x_hat, x_hat_dot_raw);
    s_resolver_last_cycle_id = snapshot.cycle_id;
    return true;
}

void resolver_task_(void)
{
    float v_s_tild[2];
    float v_m_tild[2];

    v_s_tild[0] = VS_S_VEC[0] - g_dappem_model.r_s * I_S_ref_VEC[0] - g_dappem_model.l_s * I_S_ref_dot_VEC[0];
    v_s_tild[1] = VS_S_VEC[1] - g_dappem_model.r_s * I_S_ref_VEC[1] - g_dappem_model.l_s * I_S_ref_dot_VEC[1];
    resolver_update_pair(v_s_tild, I_M_ref_VEC, g_dappem_runtime.ph_avg_s[0], g_dappem_runtime.ph_avg_s[1],
        g_dappem_runtime.x_avg_s, &x_hat_s_old, true, &x_hat_s, &x_hat_s_dot);

    v_m_tild[0] = VS_M_VEC[0] - g_dappem_model.r_m * I_M_ref_VEC[0] - g_dappem_model.l_m * I_M_ref_dot_VEC[0];
    v_m_tild[1] = VS_M_VEC[1] - g_dappem_model.r_m * I_M_ref_VEC[1] - g_dappem_model.l_m * I_M_ref_dot_VEC[1];
    resolver_update_pair(v_m_tild, I_S_ref_VEC, g_dappem_runtime.ph_avg_m[0], g_dappem_runtime.ph_avg_m[1],
        g_dappem_runtime.x_avg_m, &x_hat_m_old, true, &x_hat_m, &x_hat_m_dot);
}
