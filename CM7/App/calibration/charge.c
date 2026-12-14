#include "charge.h"

#include <math.h>
#include <string.h>

#include "dappem_global.h"
#include "dab.h"
#include "esp_log.h"
#include "ledc_pwm_main.h"
#include "reciprocation.h"
#include "resistance.h"

typedef struct {
    bool active;
    bool ramp_down;
    bool stator_enable[2];
    bool mover_rectify_enable;
    bool mover_enable[2];
    float amp[2];
    float freq[2];
    float theta[2];
    float start_ref[2];
    float prev_ref[2];
    int transition_tick;
} charge_context_t;

static const char *TAG = "charge_mode";
static const float CHARGE_MAX_CURRENT_A = 80.0f;
static const float CHARGE_MAX_FREQ_HZ = 1000.0f;
static const float CHARGE_MAX_AMP_A = 80.0f;
static const int CHARGE_SOFT_STEPS = 10192;
static charge_context_t s_charge = {0};
static soft_Handle s_charge_soft[2] = {NULL, NULL};

static float charge_wrap_theta(float theta)
{
    const float two_pi = 2.0f * (float)M_PI;

    if (!isfinite(theta)) {
        return 0.0f;
    }

    while (theta >= two_pi) {
        theta -= two_pi;
    }
    while (theta < 0.0f) {
        theta += two_pi;
    }

    return theta;
}

static void charge_state_to_pwm(uint8_t state, float duty, uint32_t *duty_l, uint32_t *duty_r)
{
    uint32_t duty_pwm = 0U;

    if (!isfinite(duty) || (duty < 0.0f)) {
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }

    duty_pwm = (uint32_t)(duty * (float)DAPPEM_PWM_MAX_DUTY);
    *duty_l = 0U;
    *duty_r = 0U;

    if (state == 1U) {
        *duty_l = duty_pwm;
    } else if (state == 2U) {
        *duty_r = duty_pwm;
    }
}

static void charge_sync_vs_and_pwm_locked(float duty_sa, float duty_sb, float duty_ma, float duty_mb)
{
    uint8_t state_sa = HBridge_get_state(g_dappem_runtime.hb_stator[0]);
    uint8_t state_sb = HBridge_get_state(g_dappem_runtime.hb_stator[1]);
    uint8_t state_ma = HBridge_get_state(g_dappem_runtime.hb_mover[0]);
    uint8_t state_mb = HBridge_get_state(g_dappem_runtime.hb_mover[1]);
    uint32_t duty_l = 0U;
    uint32_t duty_r = 0U;
    uint32_t pwm_duty[8] = {0};

    VS_S_prev_VEC[0] = VS_S_VEC[0];
    VS_S_prev_VEC[1] = VS_S_VEC[1];
    VS_M_prev_VEC[0] = VS_M_VEC[0];
    VS_M_prev_VEC[1] = VS_M_VEC[1];

    VS_S_VEC[0] = HBridge_get_vs(g_dappem_runtime.hb_stator[0]);
    VS_S_VEC[1] = HBridge_get_vs(g_dappem_runtime.hb_stator[1]);
    VS_M_VEC[0] = HBridge_get_vs(g_dappem_runtime.hb_mover[0]);
    VS_M_VEC[1] = HBridge_get_vs(g_dappem_runtime.hb_mover[1]);

    charge_state_to_pwm(state_sa, duty_sa, &duty_l, &duty_r);
    pwm_duty[2] = duty_l;
    pwm_duty[3] = duty_r;

    charge_state_to_pwm(state_sb, duty_sb, &duty_l, &duty_r);
    pwm_duty[0] = duty_l;
    pwm_duty[1] = duty_r;

    charge_state_to_pwm(state_ma, duty_ma, &duty_l, &duty_r);
    pwm_duty[6] = duty_l;
    pwm_duty[7] = duty_r;

    charge_state_to_pwm(state_mb, duty_mb, &duty_l, &duty_r);
    pwm_duty[4] = duty_l;
    pwm_duty[5] = duty_r;

    set_hb_mw_pwm_all(pwm_duty);

    HB_state[hb_buf_wptr] = state_sb | (uint8_t)(state_sa << 2) | (uint8_t)(state_mb << 4) | (uint8_t)(state_ma << 6);
    VS_B[hb_buf_wptr][0] = VS_S_VEC[0];
    VS_B[hb_buf_wptr][1] = VS_S_VEC[1];
    VS_B[hb_buf_wptr][2] = VS_M_VEC[0];
    VS_B[hb_buf_wptr][3] = VS_M_VEC[1];
    hb_buf_wptr = (hb_buf_wptr + 1) % DAPPEM_HB_STATE_BUF_SIZE;
}

static void charge_zero_references_locked(void)
{
    I_S_ref_old_VEC[0] = I_S_ref_VEC[0];
    I_S_ref_old_VEC[1] = I_S_ref_VEC[1];
    I_M_ref_old_VEC[0] = I_M_ref_VEC[0];
    I_M_ref_old_VEC[1] = I_M_ref_VEC[1];

    I_S_ref_VEC[0] = 0.0f;
    I_S_ref_VEC[1] = 0.0f;
    I_S_ref_dot_VEC[0] = 0.0f;
    I_S_ref_dot_VEC[1] = 0.0f;
    I_M_ref_VEC[0] = 0.0f;
    I_M_ref_VEC[1] = 0.0f;
    I_M_ref_dot_VEC[0] = 0.0f;
    I_M_ref_dot_VEC[1] = 0.0f;
}

static void charge_force_all_off_locked(void)
{
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);
    charge_zero_references_locked();
    charge_sync_vs_and_pwm_locked(0.0f, 0.0f, 0.0f, 0.0f);
}

static void charge_apply_transition_refs(float ref_a, float ref_b, float prev_a, float prev_b)
{
    float di_ref[2];
    float v_ff[2];
    float duty_s[2];

    di_ref[0] = (dt > 0.0f) ? ((ref_a - prev_a) / dt) : 0.0f;
    di_ref[1] = (dt > 0.0f) ? ((ref_b - prev_b) / dt) : 0.0f;

    v_ff[0] = r_stator * ref_a + l_stator * di_ref[0];
    v_ff[1] = r_stator * ref_b + l_stator * di_ref[1];

    I_S_ref_old_VEC[0] = I_S_ref_VEC[0];
    I_S_ref_old_VEC[1] = I_S_ref_VEC[1];
    I_M_ref_old_VEC[0] = I_M_ref_VEC[0];
    I_M_ref_old_VEC[1] = I_M_ref_VEC[1];

    I_S_ref_VEC[0] = ref_a;
    I_S_ref_VEC[1] = ref_b;
    I_S_ref_dot_VEC[0] = di_ref[0];
    I_S_ref_dot_VEC[1] = di_ref[1];
    I_M_ref_VEC[0] = 0.0f;
    I_M_ref_VEC[1] = 0.0f;
    I_M_ref_dot_VEC[0] = 0.0f;
    I_M_ref_dot_VEC[1] = 0.0f;

    duty_s[0] = HBridge_setVcmd(g_dappem_runtime.hb_stator[0], v_ff[0]);
    duty_s[1] = HBridge_setVcmd(g_dappem_runtime.hb_stator[1], v_ff[1]);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);

    charge_sync_vs_and_pwm_locked(duty_s[0], duty_s[1], 0.0f, 0.0f);
}

static void charge_apply_mode_refs(float ref_a, float ref_b, float prev_a, float prev_b)
{
    float di_ref[2];
    float v_ff[2];
    float duty_s[2] = {0.0f, 0.0f};
    float duty_m[2] = {0.0f, 0.0f};

    di_ref[0] = (dt > 0.0f) ? ((ref_a - prev_a) / dt) : 0.0f;
    di_ref[1] = (dt > 0.0f) ? ((ref_b - prev_b) / dt) : 0.0f;

    v_ff[0] = r_stator * ref_a + l_stator * di_ref[0];
    v_ff[1] = r_stator * ref_b + l_stator * di_ref[1];

    I_S_ref_old_VEC[0] = I_S_ref_VEC[0];
    I_S_ref_old_VEC[1] = I_S_ref_VEC[1];
    I_M_ref_old_VEC[0] = I_M_ref_VEC[0];
    I_M_ref_old_VEC[1] = I_M_ref_VEC[1];

    I_S_ref_VEC[0] = ref_a;
    I_S_ref_VEC[1] = ref_b;
    I_S_ref_dot_VEC[0] = di_ref[0];
    I_S_ref_dot_VEC[1] = di_ref[1];
    I_M_ref_VEC[0] = 0.0f;
    I_M_ref_VEC[1] = 0.0f;
    I_M_ref_dot_VEC[0] = 0.0f;
    I_M_ref_dot_VEC[1] = 0.0f;

    if (s_charge.stator_enable[0]) {
        duty_s[0] = HBridge_setVcmd(g_dappem_runtime.hb_stator[0], v_ff[0]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, 0U);
    }

    if (s_charge.stator_enable[1]) {
        duty_s[1] = HBridge_setVcmd(g_dappem_runtime.hb_stator[1], v_ff[1]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, 0U);
    }

    if (s_charge.mover_rectify_enable && s_charge.mover_enable[0] && s_charge.stator_enable[0]) {
        duty_m[0] = HBridge_setVcmd(g_dappem_runtime.hb_mover[0], v_ff[0]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    }

    if (s_charge.mover_rectify_enable && s_charge.mover_enable[1] && s_charge.stator_enable[1]) {
        duty_m[1] = HBridge_setVcmd(g_dappem_runtime.hb_mover[1], v_ff[1]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);
    }

    charge_sync_vs_and_pwm_locked(duty_s[0], duty_s[1], duty_m[0], duty_m[1]);
}

void charge_mode_init(void)
{
    memset(&s_charge, 0, sizeof(s_charge));

    if (s_charge_soft[0] == NULL) {
        s_charge_soft[0] = soft_create_with_steps_id(CHARGE_SOFT_STEPS, (hbridgeString)"charge_sa");
    } else {
        soft_init(s_charge_soft[0], CHARGE_SOFT_STEPS);
    }

    if (s_charge_soft[1] == NULL) {
        s_charge_soft[1] = soft_create_with_steps_id(CHARGE_SOFT_STEPS, (hbridgeString)"charge_sb");
    } else {
        soft_init(s_charge_soft[1], CHARGE_SOFT_STEPS);
    }

    soft_reset(s_charge_soft[0]);
    soft_reset(s_charge_soft[1]);
    charge_force_all_off_locked();
}

bool charge_mode_start(bool stator_a_enable,
                       float i_amp_a,
                       float freq_a,
                       bool stator_b_enable,
                       float i_amp_b,
                       float freq_b,
                       bool mover_rectify_enable,
                       bool mover_a_enable,
                       bool mover_b_enable)
{
    if (s_charge.active || resistance_calibration_is_active() || dab_mode_is_active() || reciprocation_mode_is_active()) {
        return false;
    }

    if (!isfinite(i_amp_a) || !isfinite(freq_a) || !isfinite(i_amp_b) || !isfinite(freq_b)) {
        return false;
    }

    if ((i_amp_a < 0.0f) || (i_amp_b < 0.0f) ||
        (freq_a < 0.0f) || (freq_b < 0.0f) ||
        (i_amp_a > CHARGE_MAX_AMP_A) || (i_amp_b > CHARGE_MAX_AMP_A) ||
        (freq_a > CHARGE_MAX_FREQ_HZ) || (freq_b > CHARGE_MAX_FREQ_HZ)) {
        return false;
    }

    memset(&s_charge, 0, sizeof(s_charge));
    s_charge.active = true;
    s_charge.ramp_down = true;
    s_charge.stator_enable[0] = stator_a_enable;
    s_charge.stator_enable[1] = stator_b_enable;
    s_charge.mover_rectify_enable = mover_rectify_enable;
    s_charge.mover_enable[0] = mover_a_enable;
    s_charge.mover_enable[1] = mover_b_enable;
    s_charge.amp[0] = i_amp_a;
    s_charge.freq[0] = freq_a;
    s_charge.amp[1] = i_amp_b;
    s_charge.freq[1] = freq_b;
    s_charge.start_ref[0] = I_S_ref_VEC[0];
    s_charge.start_ref[1] = I_S_ref_VEC[1];
    s_charge.prev_ref[0] = I_S_ref_VEC[0];
    s_charge.prev_ref[1] = I_S_ref_VEC[1];
    s_charge.transition_tick = 0;
    soft_reset(s_charge_soft[0]);
    soft_reset(s_charge_soft[1]);

    ESP_LOGI(TAG,
             "started: sa=%d amp_a=%0.3f freq_a=%0.3f sb=%d amp_b=%0.3f freq_b=%0.3f rectify=%d ma=%d mb=%d start_ref=(%0.3f,%0.3f)",
             s_charge.stator_enable[0] ? 1 : 0,
             s_charge.amp[0],
             s_charge.freq[0],
             s_charge.stator_enable[1] ? 1 : 0,
             s_charge.amp[1],
             s_charge.freq[1],
             s_charge.mover_rectify_enable ? 1 : 0,
             s_charge.mover_enable[0] ? 1 : 0,
             s_charge.mover_enable[1] ? 1 : 0,
             s_charge.start_ref[0],
             s_charge.start_ref[1]);

    return true;
}

void charge_mode_abort(void)
{
    if (!s_charge.active) {
        return;
    }

    charge_force_all_off_locked();
    memset(&s_charge, 0, sizeof(s_charge));
    ESP_LOGW(TAG, "stopped");
}

bool charge_mode_is_active(void)
{
    return s_charge.active;
}

void charge_mode_step(void)
{
    float i_meas[2];
    float omega[2];
    float amp_soft[2];
    float i_ref[2];

    if (!s_charge.active) {
        return;
    }

    i_meas[0] = adc_stator[0];
    i_meas[1] = adc_stator[1];

    if ((s_charge.stator_enable[0] && (fabsf(i_meas[0]) > CHARGE_MAX_CURRENT_A)) ||
        (s_charge.stator_enable[1] && (fabsf(i_meas[1]) > CHARGE_MAX_CURRENT_A))) {
        ESP_LOGE(TAG, "overcurrent: ia=%0.3fA ib=%0.3fA", i_meas[0], i_meas[1]);
        charge_mode_abort();
        return;
    }

    if (s_charge.ramp_down) {
        i_ref[0] = soft_fall(s_charge_soft[0], s_charge.start_ref[0]);
        i_ref[1] = soft_fall(s_charge_soft[1], s_charge.start_ref[1]);
        charge_apply_transition_refs(i_ref[0], i_ref[1], s_charge.prev_ref[0], s_charge.prev_ref[1]);
        s_charge.prev_ref[0] = i_ref[0];
        s_charge.prev_ref[1] = i_ref[1];
        s_charge.transition_tick++;

        if (s_charge.transition_tick >= CHARGE_SOFT_STEPS) {
            s_charge.ramp_down = false;
            s_charge.transition_tick = 0;
            s_charge.prev_ref[0] = 0.0f;
            s_charge.prev_ref[1] = 0.0f;
            soft_reset(s_charge_soft[0]);
            soft_reset(s_charge_soft[1]);
        }
        return;
    }

    omega[0] = 2.0f * (float)M_PI * s_charge.freq[0];
    omega[1] = 2.0f * (float)M_PI * s_charge.freq[1];
    amp_soft[0] = soft_rise(s_charge_soft[0], s_charge.amp[0]);
    amp_soft[1] = soft_rise(s_charge_soft[1], s_charge.amp[1]);

    s_charge.theta[0] = charge_wrap_theta(s_charge.theta[0] + omega[0] * dt);
    s_charge.theta[1] = charge_wrap_theta(s_charge.theta[1] + omega[1] * dt);

    i_ref[0] = s_charge.stator_enable[0] ? (amp_soft[0] * sinf(s_charge.theta[0])) : 0.0f;
    i_ref[1] = s_charge.stator_enable[1] ? (amp_soft[1] * sinf(s_charge.theta[1])) : 0.0f;

    charge_apply_mode_refs(i_ref[0], i_ref[1], s_charge.prev_ref[0], s_charge.prev_ref[1]);
    s_charge.prev_ref[0] = i_ref[0];
    s_charge.prev_ref[1] = i_ref[1];
}
