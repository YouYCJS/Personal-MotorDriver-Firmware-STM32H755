#include "dappem_global.h"

#include <math.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "phase.h"

static float solve_inv(float v)
{
    return (fabsf(v) < 1.0e-9f) ? 0.0f : (1.0f / v);
}

static void buffer_currents(void)
{
    I_S_old_VEC[0] = I_S_VEC[0];
    I_S_old_VEC[1] = I_S_VEC[1];
    I_M_old_VEC[0] = I_M_VEC[0];
    I_M_old_VEC[1] = I_M_VEC[1];

    I_S_dot_old_VEC[0] = I_S_dot_VEC[0];
    I_S_dot_old_VEC[1] = I_S_dot_VEC[1];
    I_M_dot_old_VEC[0] = I_M_dot_VEC[0];
    I_M_dot_old_VEC[1] = I_M_dot_VEC[1];
}

static float electromagnetic_force(void)
{
    return I_S_VEC[0] * (F_MAT[0][0] * I_M_VEC[0] + F_MAT[0][1] * I_M_VEC[1]) +
           I_S_VEC[1] * (F_MAT[1][0] * I_M_VEC[0] + F_MAT[1][1] * I_M_VEC[1]);
}

static void compute_flux_terms(void)
{
    Phi_SS_VEC[0] = VS_S_VEC[0] - g_dappem_model.r_s * I_S_VEC[0] -
                    x_VEC[0] * (F_MAT[0][0] * I_M_VEC[0] + F_MAT[0][1] * I_M_VEC[1]);
    Phi_SS_VEC[1] = VS_S_VEC[1] - g_dappem_model.r_s * I_S_VEC[1] -
                    x_VEC[0] * (F_MAT[1][0] * I_M_VEC[0] + F_MAT[1][1] * I_M_VEC[1]);

    Phi_MM_VEC[0] = VS_M_VEC[0] - g_dappem_model.r_m * I_M_VEC[0] -
                    x_VEC[0] * (F_MAT[0][0] * I_S_VEC[0] + F_MAT[1][0] * I_S_VEC[1]);
    Phi_MM_VEC[1] = VS_M_VEC[1] - g_dappem_model.r_m * I_M_VEC[1] -
                    x_VEC[0] * (F_MAT[0][1] * I_S_VEC[0] + F_MAT[1][1] * I_S_VEC[1]);

    Phi_SM_VEC[0] = M_MAT[0][0] * I_M_VEC[0] + M_MAT[0][1] * I_M_VEC[1];
    Phi_SM_VEC[1] = M_MAT[1][0] * I_M_VEC[0] + M_MAT[1][1] * I_M_VEC[1];
    Phi_MS_VEC[0] = M_MAT[0][0] * I_S_VEC[0] + M_MAT[1][0] * I_S_VEC[1];
    Phi_MS_VEC[1] = M_MAT[0][1] * I_S_VEC[0] + M_MAT[1][1] * I_S_VEC[1];
}

static void integrate_state(float step_dt, bool use_ref_half_step)
{
    float em_theta;
    float mech_force;

    if (use_ref_half_step) {
        I_S_VEC[0] = I_S_ref_VEC[0] + I_S_ref_dot_VEC[0] * 0.5f * dt;
        I_S_VEC[1] = I_S_ref_VEC[1] + I_S_ref_dot_VEC[1] * 0.5f * dt;
        I_M_VEC[0] = I_M_ref_VEC[0] + I_M_ref_dot_VEC[0] * 0.5f * dt;
        I_M_VEC[1] = I_M_ref_VEC[1] + I_M_ref_dot_VEC[1] * 0.5f * dt;
    }

    f_EM = electromagnetic_force();
    em_theta = wrap_angle_pm_pi(g_dappem_model.k * x_VEC[1] - (ang_s - ang_m));
    f_EM_ = -amp_m * amp_s * g_dappem_model.k_m_c *
            sinf(em_theta);

    mech_force = f_EM + f_ext;
    x_dot_VEC[0] = A_MAT[0][0] * x_VEC[0] + A_MAT[0][1] * x_VEC[1] + B_MAT[0] * mech_force;
    x_dot_VEC[1] = x_VEC[0];
    x_VEC[0] += x_dot_VEC[0] * step_dt;
    x_VEC[1] += x_dot_VEC[1] * step_dt;

    compute_flux_terms();

    I_S_dot_VEC[0] = g_dappem_model.a_s * Phi_SS_VEC[0] +
                     LPM_I_SM_MAT[0][0] * Phi_MM_VEC[0] + LPM_I_SM_MAT[0][1] * Phi_MM_VEC[1];
    I_S_dot_VEC[1] = g_dappem_model.a_s * Phi_SS_VEC[1] +
                     LPM_I_SM_MAT[1][0] * Phi_MM_VEC[0] + LPM_I_SM_MAT[1][1] * Phi_MM_VEC[1];
    I_S_VEC[0] += I_S_dot_VEC[0] * step_dt;
    I_S_VEC[1] += I_S_dot_VEC[1] * step_dt;

    I_M_dot_VEC[0] = g_dappem_model.a_m * Phi_MM_VEC[0] +
                     LPM_I_SM_MAT[0][0] * Phi_SS_VEC[0] + LPM_I_SM_MAT[1][0] * Phi_SS_VEC[1];
    I_M_dot_VEC[1] = g_dappem_model.a_m * Phi_MM_VEC[1] +
                     LPM_I_SM_MAT[0][1] * Phi_SS_VEC[0] + LPM_I_SM_MAT[1][1] * Phi_SS_VEC[1];
    I_M_VEC[0] += I_M_dot_VEC[0] * step_dt;
    I_M_VEC[1] += I_M_dot_VEC[1] * step_dt;

    dapp_mat_update();
}

void dapp_solve_rk1(void)
{
    buffer_currents();
    integrate_state(dt, false);
}

void dapp_solve_rk2_m0(void)
{
    buffer_currents();
    integrate_state(0.5f * dt, false);
}

void dapp_solve_rk2_m1(void)
{
    buffer_currents();
    integrate_state(0.5f * dt, true);
}

void dapp_solve_process(void *p)
{
    const int max_loop = 10000;
    int loops = 0;
    int dur = 0;
    int max_dif = 0;

    (void)p;
    cntl_run_sum = 0;

    while (1) {
        if ((control_mutex == NULL) || (xSemaphoreTake(control_mutex, portMAX_DELAY) == pdTRUE)) {
            int dif;
            uint64_t start = esp_timer_get_time();

            dapp_solve_rk1();
            pack_data(&DAPP_DATA);

            dif = (int)(esp_timer_get_time() - start);
            dur += dif;
            if (dif > max_dif) {
                max_dif = dif;
            }

            loops++;
            if (loops >= max_loop) {
                loops = 0;
                cntl_run_sum = dur;
                cntl_max_dif = max_dif;
                dur = 0;
                max_dif = 0;
            }

            if (control_mutex == NULL) {
                vTaskDelay(1);
            }
        }
        taskYIELD();
    }
}

void sim_adc(void)
{
    adc_sim_stator[0] = (int16_t)(adc_zero_12bit * (I_S_VEC[0] + adc_max_current) * solve_inv(adc_max_current));
    adc_sim_stator[1] = (int16_t)(adc_zero_12bit * (I_S_VEC[1] + adc_max_current) * solve_inv(adc_max_current));
    adc_sim_mover[0] = (int16_t)(adc_zero_12bit * (I_M_VEC[0] + adc_max_current) * solve_inv(adc_max_current));
    adc_sim_mover[1] = (int16_t)(adc_zero_12bit * (I_M_VEC[1] + adc_max_current) * solve_inv(adc_max_current));
}

void sim_motion(void)
{
    float em_theta = wrap_angle_pm_pi(g_dappem_model.k * x_VEC[1] - (ang_s - ang_m));

    f_EM = amp_m * amp_s * g_dappem_model.k_m_c *
           sinf(em_theta);
    x_dot_VEC[0] = A_MAT[0][0] * x_VEC[0] + A_MAT[0][1] * x_VEC[1] + B_MAT[0] * f_EM;
    x_dot_VEC[1] = x_VEC[0];
    x_VEC[0] += x_dot_VEC[0] * dt;
    x_VEC[1] += x_dot_VEC[1] * dt;
}
