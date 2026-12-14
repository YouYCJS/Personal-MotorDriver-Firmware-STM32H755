#include "resistance.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>

#include "charge.h"
#include "dab.h"
#include "dappem_global.h"
#include "esp_log.h"
#include "ledc_pwm_main.h"
#include "reciprocation.h"

typedef enum {
    RES_STATE_IDLE = 0,
    RES_STATE_APPLY_POS,
    RES_STATE_SETTLE_POS,
    RES_STATE_SAMPLE_POS,
    RES_STATE_OFF_GAP,
    RES_STATE_APPLY_NEG,
    RES_STATE_SETTLE_NEG,
    RES_STATE_SAMPLE_NEG,
    RES_STATE_COMPUTE,
    RES_STATE_DONE,
    RES_STATE_ERROR,
} resistance_state_t;

typedef struct {
    bool active;
    bool summary_logged;
    resistance_state_t state;
    resistance_coil_t coil;
    uint32_t tick_in_state;
    uint32_t sample_count;
    float sample_sum;
    resistance_result_t results[RES_COIL_COUNT];
} resistance_context_t;

static const char *TAG = "cal_resistance";
static resistance_context_t s_ctx = {0};

static const uint32_t RES_SETTLE_TICKS = 100U;
static const uint32_t RES_SAMPLE_TICKS = 50U;
static const uint32_t RES_OFF_GAP_TICKS = 25U;
static const float RES_MAX_CURRENT_A = 80.0f;

static void resistance_force_all_off_locked(void);
static void resistance_apply_mode_locked(resistance_coil_t coil, uint8_t mode);

const char *resistance_calibration_coil_name(resistance_coil_t coil)
{
    switch (coil) {
    case RES_COIL_STATOR_A:
        return "stator_a";
    case RES_COIL_STATOR_B:
        return "stator_b";
    case RES_COIL_MOVER_A:
        return "mover_a";
    case RES_COIL_MOVER_B:
        return "mover_b";
    default:
        return "unknown";
    }
}

static float resistance_read_current_locked(resistance_coil_t coil)
{
    switch (coil) {
    case RES_COIL_STATOR_A:
        return adc_stator[0];
    case RES_COIL_STATOR_B:
        return adc_stator[1];
    case RES_COIL_MOVER_A:
        return adc_mover[0];
    case RES_COIL_MOVER_B:
        return adc_mover[1];
    default:
        return 0.0f;
    }
}

static void resistance_state_to_pwm(uint8_t state, uint32_t *duty_l, uint32_t *duty_r)
{
    *duty_l = 0U;
    *duty_r = 0U;

    if (state == 1U) {
        *duty_l = DAPPEM_PWM_MAX_DUTY;
    } else if (state == 2U) {
        *duty_r = DAPPEM_PWM_MAX_DUTY;
    }
}

static void resistance_sync_vs_and_pwm_locked(void)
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

    resistance_state_to_pwm(state_sa, &duty_l, &duty_r);
    pwm_duty[2] = duty_l;
    pwm_duty[3] = duty_r;

    resistance_state_to_pwm(state_sb, &duty_l, &duty_r);
    pwm_duty[0] = duty_l;
    pwm_duty[1] = duty_r;

    resistance_state_to_pwm(state_ma, &duty_l, &duty_r);
    pwm_duty[6] = duty_l;
    pwm_duty[7] = duty_r;

    resistance_state_to_pwm(state_mb, &duty_l, &duty_r);
    pwm_duty[4] = duty_l;
    pwm_duty[5] = duty_r;

    set_hb_mw_pwm_all(pwm_duty);
}

static void resistance_force_all_off_locked(void)
{
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, 0U);
    HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, 0U);
    resistance_sync_vs_and_pwm_locked();
}

static void resistance_apply_mode_locked(resistance_coil_t coil, uint8_t mode)
{
    resistance_force_all_off_locked();

    switch (coil) {
    case RES_COIL_STATOR_A:
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[0], 0.0f, mode);
        break;
    case RES_COIL_STATOR_B:
        HBridge_setSW_I_cal(g_dappem_runtime.hb_stator[1], 0.0f, mode);
        break;
    case RES_COIL_MOVER_A:
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[0], 0.0f, mode);
        break;
    case RES_COIL_MOVER_B:
        HBridge_setSW_I_cal(g_dappem_runtime.hb_mover[1], 0.0f, mode);
        break;
    default:
        break;
    }

    resistance_sync_vs_and_pwm_locked();
}

static void resistance_change_state_locked(resistance_state_t next_state)
{
    s_ctx.state = next_state;
    s_ctx.tick_in_state = 0U;
}

void resistance_calibration_init(void)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    resistance_force_all_off_locked();
}

bool resistance_calibration_start_all(void)
{
    bool started = false;

    if (!s_ctx.active && !charge_mode_is_active() && !dab_mode_is_active() && !reciprocation_mode_is_active()) {
        memset(&s_ctx, 0, sizeof(s_ctx));
        s_ctx.active = true;
        s_ctx.coil = RES_COIL_STATOR_A;
        s_ctx.state = RES_STATE_APPLY_POS;
        started = true;
    }

    if (started) {
        ESP_LOGI(TAG,
                 "started (+/-V_Bat) with V_Bat=%0.3f V, settle=%" PRIu32 " ticks, sample=%" PRIu32 " ticks",
                 V_Bat, RES_SETTLE_TICKS, RES_SAMPLE_TICKS);
    }

    return started;
}

void resistance_calibration_abort(void)
{
    resistance_force_all_off_locked();
    memset(&s_ctx, 0, sizeof(s_ctx));
    ESP_LOGW(TAG, "aborted");
}

bool resistance_calibration_is_active(void)
{
    return s_ctx.active;
}

bool resistance_calibration_get_result(resistance_coil_t coil, resistance_result_t *out_result)
{
    bool ok = false;

    if ((coil < 0) || (coil >= RES_COIL_COUNT) || (out_result == NULL)) {
        return false;
    }

    *out_result = s_ctx.results[coil];
    ok = s_ctx.results[coil].valid;
    return ok;
}

static void resistance_finalize_current_coil_locked(void)
{
    resistance_result_t *result = &s_ctx.results[s_ctx.coil];
    // const float vbat = fabsf(V_Bat);
    const float vbat = 12.0;
    const float i_pos = fabsf(result->i_pos_avg);
    const float i_neg = fabsf(result->i_neg_avg);

    if ((i_pos < 1.0e-3f) || (i_neg < 1.0e-3f)) {
        result->valid = false;
        resistance_change_state_locked(RES_STATE_ERROR);
        return;
    }

    result->r_pos = vbat / i_pos;
    result->r_neg = vbat / i_neg;
    result->r_est = 0.5f * (result->r_pos + result->r_neg);
    result->valid = isfinite(result->r_est);

    ESP_LOGI(TAG,
             "%s: I+=%0.6f A I-=%0.6f A R+=%0.6f ohm R-=%0.6f ohm Rest=%0.6f ohm",
             resistance_calibration_coil_name(s_ctx.coil),
             result->i_pos_avg,
             result->i_neg_avg,
             result->r_pos,
             result->r_neg,
             result->r_est);

    if (s_ctx.coil + 1 < RES_COIL_COUNT) {
        s_ctx.coil = (resistance_coil_t)(s_ctx.coil + 1);
        resistance_change_state_locked(RES_STATE_APPLY_POS);
    } else {
        resistance_change_state_locked(RES_STATE_DONE);
    }
}

void resistance_calibration_step(void)
{
    if (!s_ctx.active) {
        return;
    }

    if ((s_ctx.state != RES_STATE_IDLE) && (fabsf(resistance_read_current_locked(s_ctx.coil)) > RES_MAX_CURRENT_A)) {
        ESP_LOGE(TAG,
                 "%s overcurrent: %0.6f A",
                 resistance_calibration_coil_name(s_ctx.coil),
                 resistance_read_current_locked(s_ctx.coil));
        resistance_change_state_locked(RES_STATE_ERROR);
    }

    switch (s_ctx.state) {
    case RES_STATE_IDLE:
        break;

    case RES_STATE_APPLY_POS:
        resistance_apply_mode_locked(s_ctx.coil, 1U);
        s_ctx.sample_sum = 0.0f;
        s_ctx.sample_count = 0U;
        resistance_change_state_locked(RES_STATE_SETTLE_POS);
        break;

    case RES_STATE_SETTLE_POS:
        s_ctx.tick_in_state++;
        if (s_ctx.tick_in_state >= RES_SETTLE_TICKS) {
            s_ctx.sample_sum = 0.0f;
            s_ctx.sample_count = 0U;
            resistance_change_state_locked(RES_STATE_SAMPLE_POS);
        }
        break;

    case RES_STATE_SAMPLE_POS:
        s_ctx.sample_sum += resistance_read_current_locked(s_ctx.coil);
        s_ctx.sample_count++;
        if (s_ctx.sample_count >= RES_SAMPLE_TICKS) {
            s_ctx.results[s_ctx.coil].i_pos_avg = s_ctx.sample_sum / (float)s_ctx.sample_count;
            resistance_force_all_off_locked();
            resistance_change_state_locked(RES_STATE_OFF_GAP);
        }
        break;

    case RES_STATE_OFF_GAP:
        s_ctx.tick_in_state++;
        if (s_ctx.tick_in_state >= RES_OFF_GAP_TICKS) {
            resistance_change_state_locked(RES_STATE_APPLY_NEG);
        }
        break;

    case RES_STATE_APPLY_NEG:
        resistance_apply_mode_locked(s_ctx.coil, 2U);
        s_ctx.sample_sum = 0.0f;
        s_ctx.sample_count = 0U;
        resistance_change_state_locked(RES_STATE_SETTLE_NEG);
        break;

    case RES_STATE_SETTLE_NEG:
        s_ctx.tick_in_state++;
        if (s_ctx.tick_in_state >= RES_SETTLE_TICKS) {
            s_ctx.sample_sum = 0.0f;
            s_ctx.sample_count = 0U;
            resistance_change_state_locked(RES_STATE_SAMPLE_NEG);
        }
        break;

    case RES_STATE_SAMPLE_NEG:
        s_ctx.sample_sum += resistance_read_current_locked(s_ctx.coil);
        s_ctx.sample_count++;
        if (s_ctx.sample_count >= RES_SAMPLE_TICKS) {
            s_ctx.results[s_ctx.coil].i_neg_avg = s_ctx.sample_sum / (float)s_ctx.sample_count;
            resistance_force_all_off_locked();
            resistance_change_state_locked(RES_STATE_COMPUTE);
        }
        break;

    case RES_STATE_COMPUTE:
        resistance_finalize_current_coil_locked();
        break;

    case RES_STATE_DONE:
        if (!s_ctx.summary_logged) {
            ESP_LOGI(TAG,
                     "done: stator_a=%0.6f stator_b=%0.6f mover_a=%0.6f mover_b=%0.6f ohm",
                     s_ctx.results[RES_COIL_STATOR_A].r_est,
                     s_ctx.results[RES_COIL_STATOR_B].r_est,
                     s_ctx.results[RES_COIL_MOVER_A].r_est,
                     s_ctx.results[RES_COIL_MOVER_B].r_est);
            s_ctx.summary_logged = true;
        }
        resistance_force_all_off_locked();
        s_ctx.active = false;
        s_ctx.state = RES_STATE_IDLE;
        break;

    case RES_STATE_ERROR:
        resistance_force_all_off_locked();
        ESP_LOGE(TAG, "failed on %s", resistance_calibration_coil_name(s_ctx.coil));
        s_ctx.active = false;
        s_ctx.state = RES_STATE_IDLE;
        break;
    }
}
