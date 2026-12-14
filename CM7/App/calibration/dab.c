#include "dab.h"

#include <math.h>
#include <string.h>

#include "charge.h"
#include "dappem_global.h"
#include "esp_log.h"
#include "ledc_pwm_main.h"
#include "reciprocation.h"
#include "resistance.h"

typedef struct {
    bool active;
    bool ramp_down;
    bool stator_enable[2];
    bool mover_enable[2];
    float amp_s;
    float amp_m;
    float freq;
    float theta;
    float cos_phi;
    float sin_phi;
    float start_ref_s[2];
    float start_ref_m[2];
    float prev_ref_s[2];
    float prev_ref_m[2];
    int transition_tick;
} dab_context_t;

static const char *TAG = "dab_mode";
static const float DAB_MAX_CURRENT_A = 80.0f;
static const float DAB_MAX_FREQ_HZ = 1000.0f;
static const float DAB_MAX_AMP_A = 80.0f;
static const int DAB_SOFT_STEPS = 4096;

static dab_context_t s_dab = {0};
static soft_Handle s_dab_soft_fall_s[2] = {NULL, NULL};
static soft_Handle s_dab_soft_fall_m[2] = {NULL, NULL};
static soft_Handle s_dab_soft_amp_s = NULL;
static soft_Handle s_dab_soft_amp_m = NULL;

static float dab_wrap_theta(float theta)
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

static void dab_state_to_pwm(uint8_t state, float duty, uint32_t *duty_l, uint32_t *duty_r)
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

static void dab_sync_vs_and_pwm_locked(float duty_sa, float duty_sb, float duty_ma, float duty_mb)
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

    dab_state_to_pwm(state_sa, duty_sa, &duty_l, &duty_r);
    pwm_duty[2] = duty_l;
    pwm_duty[3] = duty_r;

    dab_state_to_pwm(state_sb, duty_sb, &duty_l, &duty_r);
    pwm_duty[0] = duty_l;
    pwm_duty[1] = duty_r;

    dab_state_to_pwm(state_ma, duty_ma, &duty_l, &duty_r);
    pwm_duty[6] = duty_l;
    pwm_duty[7] = duty_r;

    dab_state_to_pwm(state_mb, duty_mb, &duty_l, &duty_r);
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

static void dab_zero_references_locked(void)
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

static void dab_force_all_off_locked(void)
{
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);
    dab_zero_references_locked();
    dab_sync_vs_and_pwm_locked(0.0f, 0.0f, 0.0f, 0.0f);
}

static void dab_apply_refs_locked(float is_a, float is_b, float im_a, float im_b)
{
    float di_s[2];
    float di_m[2];
    float v_ff_s[2];
    float v_ff_m[2];
    float duty_s[2] = {0.0f, 0.0f};
    float duty_m[2] = {0.0f, 0.0f};

    di_s[0] = (dt > 0.0f) ? ((is_a - s_dab.prev_ref_s[0]) / dt) : 0.0f;
    di_s[1] = (dt > 0.0f) ? ((is_b - s_dab.prev_ref_s[1]) / dt) : 0.0f;
    di_m[0] = (dt > 0.0f) ? ((im_a - s_dab.prev_ref_m[0]) / dt) : 0.0f;
    di_m[1] = (dt > 0.0f) ? ((im_b - s_dab.prev_ref_m[1]) / dt) : 0.0f;

    v_ff_s[0] = r_stator * is_a + l_stator * di_s[0];
    v_ff_s[1] = r_stator * is_b + l_stator * di_s[1];
    v_ff_m[0] = r_mover * im_a + l_mover * di_m[0];
    v_ff_m[1] = r_mover * im_b + l_mover * di_m[1];

    I_S_ref_old_VEC[0] = I_S_ref_VEC[0];
    I_S_ref_old_VEC[1] = I_S_ref_VEC[1];
    I_M_ref_old_VEC[0] = I_M_ref_VEC[0];
    I_M_ref_old_VEC[1] = I_M_ref_VEC[1];

    I_S_ref_VEC[0] = is_a;
    I_S_ref_VEC[1] = is_b;
    I_S_ref_dot_VEC[0] = di_s[0];
    I_S_ref_dot_VEC[1] = di_s[1];
    I_M_ref_VEC[0] = im_a;
    I_M_ref_VEC[1] = im_b;
    I_M_ref_dot_VEC[0] = di_m[0];
    I_M_ref_dot_VEC[1] = di_m[1];

    if (s_dab.stator_enable[0]) {
        duty_s[0] = HBridge_setVcmd(g_dappem_runtime.hb_stator[0], v_ff_s[0]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, 0U);
    }

    if (s_dab.stator_enable[1]) {
        duty_s[1] = HBridge_setVcmd(g_dappem_runtime.hb_stator[1], v_ff_s[1]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, 0U);
    }

    if (s_dab.mover_enable[0]) {
        duty_m[0] = HBridge_setVcmd(g_dappem_runtime.hb_mover[0], v_ff_m[0]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    }

    if (s_dab.mover_enable[1]) {
        duty_m[1] = HBridge_setVcmd(g_dappem_runtime.hb_mover[1], v_ff_m[1]);
    } else {
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);
    }

    dab_sync_vs_and_pwm_locked(duty_s[0], duty_s[1], duty_m[0], duty_m[1]);
}

void dab_mode_init(void)
{
    memset(&s_dab, 0, sizeof(s_dab));

    if (s_dab_soft_fall_s[0] == NULL) {
        s_dab_soft_fall_s[0] = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_sa");
    } else {
        soft_init(s_dab_soft_fall_s[0], DAB_SOFT_STEPS);
    }

    if (s_dab_soft_fall_s[1] == NULL) {
        s_dab_soft_fall_s[1] = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_sb");
    } else {
        soft_init(s_dab_soft_fall_s[1], DAB_SOFT_STEPS);
    }

    if (s_dab_soft_fall_m[0] == NULL) {
        s_dab_soft_fall_m[0] = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_ma");
    } else {
        soft_init(s_dab_soft_fall_m[0], DAB_SOFT_STEPS);
    }

    if (s_dab_soft_fall_m[1] == NULL) {
        s_dab_soft_fall_m[1] = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_mb");
    } else {
        soft_init(s_dab_soft_fall_m[1], DAB_SOFT_STEPS);
    }

    if (s_dab_soft_amp_s == NULL) {
        s_dab_soft_amp_s = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_amp_s");
    } else {
        soft_init(s_dab_soft_amp_s, DAB_SOFT_STEPS);
    }

    if (s_dab_soft_amp_m == NULL) {
        s_dab_soft_amp_m = soft_create_with_steps_id(DAB_SOFT_STEPS, (hbridgeString)"dab_amp_m");
    } else {
        soft_init(s_dab_soft_amp_m, DAB_SOFT_STEPS);
    }

    soft_reset(s_dab_soft_fall_s[0]);
    soft_reset(s_dab_soft_fall_s[1]);
    soft_reset(s_dab_soft_fall_m[0]);
    soft_reset(s_dab_soft_fall_m[1]);
    soft_reset(s_dab_soft_amp_s);
    soft_reset(s_dab_soft_amp_m);
    dab_force_all_off_locked();
}

bool dab_mode_start(bool stator_a_enable,
                    bool stator_b_enable,
                    bool mover_a_enable,
                    bool mover_b_enable,
                    float amp_stator,
                    float amp_mover,
                    float freq_hz,
                    float phase_deg)
{
    float phi_rad = 0.0f;

    if (s_dab.active || resistance_calibration_is_active() || charge_mode_is_active() || reciprocation_mode_is_active()) {
        return false;
    }

    if (!isfinite(amp_stator) || !isfinite(amp_mover) || !isfinite(freq_hz) || !isfinite(phase_deg)) {
        return false;
    }

    if ((amp_stator < 0.0f) || (amp_mover < 0.0f) || (freq_hz < 0.0f) ||
        (amp_stator > DAB_MAX_AMP_A) || (amp_mover > DAB_MAX_AMP_A) || (freq_hz > DAB_MAX_FREQ_HZ)) {
        return false;
    }

    memset(&s_dab, 0, sizeof(s_dab));
    s_dab.active = true;
    s_dab.ramp_down = true;
    s_dab.stator_enable[0] = stator_a_enable;
    s_dab.stator_enable[1] = stator_b_enable;
    s_dab.mover_enable[0] = mover_a_enable;
    s_dab.mover_enable[1] = mover_b_enable;
    s_dab.amp_s = amp_stator;
    s_dab.amp_m = amp_mover;
    s_dab.freq = freq_hz;
    s_dab.theta = 0.0f;
    s_dab.start_ref_s[0] = I_S_ref_VEC[0];
    s_dab.start_ref_s[1] = I_S_ref_VEC[1];
    s_dab.start_ref_m[0] = I_M_ref_VEC[0];
    s_dab.start_ref_m[1] = I_M_ref_VEC[1];
    s_dab.prev_ref_s[0] = I_S_ref_VEC[0];
    s_dab.prev_ref_s[1] = I_S_ref_VEC[1];
    s_dab.prev_ref_m[0] = I_M_ref_VEC[0];
    s_dab.prev_ref_m[1] = I_M_ref_VEC[1];
    s_dab.transition_tick = 0;

    phi_rad = phase_deg * ((float)M_PI / 180.0f);
    s_dab.cos_phi = cosf(phi_rad);
    s_dab.sin_phi = sinf(phi_rad);

    soft_reset(s_dab_soft_fall_s[0]);
    soft_reset(s_dab_soft_fall_s[1]);
    soft_reset(s_dab_soft_fall_m[0]);
    soft_reset(s_dab_soft_fall_m[1]);
    soft_reset(s_dab_soft_amp_s);
    soft_reset(s_dab_soft_amp_m);

    ESP_LOGI(TAG,
             "started: sa=%d sb=%d ma=%d mb=%d amp_s=%0.3f amp_m=%0.3f freq=%0.3f phase_deg=%0.3f",
             s_dab.stator_enable[0] ? 1 : 0,
             s_dab.stator_enable[1] ? 1 : 0,
             s_dab.mover_enable[0] ? 1 : 0,
             s_dab.mover_enable[1] ? 1 : 0,
             s_dab.amp_s,
             s_dab.amp_m,
             s_dab.freq,
             phase_deg);

    return true;
}

void dab_mode_abort(void)
{
    if (!s_dab.active) {
        return;
    }

    dab_force_all_off_locked();
    memset(&s_dab, 0, sizeof(s_dab));
    ESP_LOGW(TAG, "stopped");
}

bool dab_mode_is_active(void)
{
    return s_dab.active;
}

void dab_mode_step(void)
{
    float i_meas_s[2];
    float i_meas_m[2];
    float omega = 0.0f;
    float amp_s_soft = 0.0f;
    float amp_m_soft = 0.0f;
    float u[2];
    float v[2];
    float is_a = 0.0f;
    float is_b = 0.0f;
    float im_a = 0.0f;
    float im_b = 0.0f;

    if (!s_dab.active) {
        return;
    }

    i_meas_s[0] = adc_stator[0];
    i_meas_s[1] = adc_stator[1];
    i_meas_m[0] = adc_mover[0];
    i_meas_m[1] = adc_mover[1];

    if ((s_dab.stator_enable[0] && (fabsf(i_meas_s[0]) > DAB_MAX_CURRENT_A)) ||
        (s_dab.stator_enable[1] && (fabsf(i_meas_s[1]) > DAB_MAX_CURRENT_A)) ||
        (s_dab.mover_enable[0] && (fabsf(i_meas_m[0]) > DAB_MAX_CURRENT_A)) ||
        (s_dab.mover_enable[1] && (fabsf(i_meas_m[1]) > DAB_MAX_CURRENT_A))) {
        ESP_LOGE(TAG,
                 "overcurrent: is=(%0.3f,%0.3f) im=(%0.3f,%0.3f)",
                 i_meas_s[0], i_meas_s[1], i_meas_m[0], i_meas_m[1]);
        dab_mode_abort();
        return;
    }

    if (s_dab.ramp_down) {
        is_a = soft_fall(s_dab_soft_fall_s[0], s_dab.start_ref_s[0]);
        is_b = soft_fall(s_dab_soft_fall_s[1], s_dab.start_ref_s[1]);
        im_a = soft_fall(s_dab_soft_fall_m[0], s_dab.start_ref_m[0]);
        im_b = soft_fall(s_dab_soft_fall_m[1], s_dab.start_ref_m[1]);

        dab_apply_refs_locked(is_a, is_b, im_a, im_b);
        s_dab.prev_ref_s[0] = is_a;
        s_dab.prev_ref_s[1] = is_b;
        s_dab.prev_ref_m[0] = im_a;
        s_dab.prev_ref_m[1] = im_b;
        s_dab.transition_tick++;

        if (s_dab.transition_tick >= DAB_SOFT_STEPS) {
            s_dab.ramp_down = false;
            s_dab.transition_tick = 0;
            s_dab.prev_ref_s[0] = 0.0f;
            s_dab.prev_ref_s[1] = 0.0f;
            s_dab.prev_ref_m[0] = 0.0f;
            s_dab.prev_ref_m[1] = 0.0f;
            soft_reset(s_dab_soft_amp_s);
            soft_reset(s_dab_soft_amp_m);
        }
        return;
    }

    omega = 2.0f * (float)M_PI * s_dab.freq;
    amp_s_soft = soft_rise(s_dab_soft_amp_s, s_dab.amp_s);
    amp_m_soft = soft_rise(s_dab_soft_amp_m, s_dab.amp_m);

    s_dab.theta = dab_wrap_theta(s_dab.theta + omega * dt);

    u[0] = cosf(s_dab.theta);
    u[1] = sinf(s_dab.theta);
    v[0] = s_dab.cos_phi * u[0] - s_dab.sin_phi * u[1];
    v[1] = s_dab.sin_phi * u[0] + s_dab.cos_phi * u[1];

    if (s_dab.stator_enable[0]) {
        is_a = amp_s_soft * u[0];
    }
    if (s_dab.stator_enable[1]) {
        is_b = amp_s_soft * u[1];
    }
    if (s_dab.mover_enable[0]) {
        im_a = amp_m_soft * v[0];
    }
    if (s_dab.mover_enable[1]) {
        im_b = amp_m_soft * v[1];
    }

    dab_apply_refs_locked(is_a, is_b, im_a, im_b);
    s_dab.prev_ref_s[0] = is_a;
    s_dab.prev_ref_s[1] = is_b;
    s_dab.prev_ref_m[0] = im_a;
    s_dab.prev_ref_m[1] = im_b;
}
