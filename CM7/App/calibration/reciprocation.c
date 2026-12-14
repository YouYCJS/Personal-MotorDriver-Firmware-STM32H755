#include "reciprocation.h"

#include <math.h>
#include <string.h>

#include "charge.h"
#include "dab.h"
#include "dappem_global.h"
#include "esp_log.h"
#include "resistance.h"

typedef struct {
    bool active;
    float center;
    float amplitude;
    float frequency_hz;
    float time_s;
    float last_cmd_pos;
    int waveform;
} reciprocation_context_t;

static const char *TAG = "recip_mode";
static const float RECIP_MAX_CMD_POS = 1000.0f;
static const float RECIP_MAX_FREQUENCY_HZ = 1000.0f;
static const float RECIP_MIN_DT_S = 1.0e-6f;
static const float RECIP_TWO_PI = 6.28318530717958647692f;
static const int RECIP_WAVEFORM_SINE = 0;
static const int RECIP_WAVEFORM_TRIANGLE = 1;

static reciprocation_context_t s_recip = {0};

static bool reciprocation_is_blocked_by_exclusive_mode(void)
{
    return resistance_calibration_is_active() || charge_mode_is_active() || dab_mode_is_active();
}

static float reciprocation_triangle_wave(float cycles)
{
    float phase = cycles - floorf(cycles);

    if (phase < 0.0f) {
        phase += 1.0f;
    }

    if (phase < 0.25f) {
        return 4.0f * phase;
    }
    if (phase < 0.75f) {
        return 2.0f - (4.0f * phase);
    }
    return -4.0f + (4.0f * phase);
}

static float reciprocation_unit_wave(float time_s)
{
    if (s_recip.waveform == RECIP_WAVEFORM_TRIANGLE) {
        return reciprocation_triangle_wave(s_recip.frequency_hz * time_s);
    }

    return sinf(RECIP_TWO_PI * s_recip.frequency_hz * time_s);
}

static void reciprocation_apply_cmd_pos(float position)
{
    cmd_vel = 0.0f;
    cmd_pos = position;
    s_recip.last_cmd_pos = position;
    set_cmds();
}

void reciprocation_mode_init(void)
{
    memset(&s_recip, 0, sizeof(s_recip));
}

bool reciprocation_mode_start(float center, float cmd_pos_amplitude, float frequency_hz, int waveform)
{
    float amplitude = fabsf(cmd_pos_amplitude);
    float frequency = fabsf(frequency_hz);

    if (reciprocation_is_blocked_by_exclusive_mode()) {
        return false;
    }

    if (!isfinite(center) ||
        !isfinite(amplitude) ||
        !isfinite(frequency) ||
        (fabsf(center) > RECIP_MAX_CMD_POS) ||
        (amplitude <= 0.0f) ||
        (amplitude > RECIP_MAX_CMD_POS) ||
        (frequency <= 0.0f) ||
        (frequency > RECIP_MAX_FREQUENCY_HZ)) {
        return false;
    }

    memset(&s_recip, 0, sizeof(s_recip));
    s_recip.active = true;
    s_recip.center = center;
    s_recip.amplitude = amplitude;
    s_recip.frequency_hz = frequency;
    s_recip.waveform = (waveform == RECIP_WAVEFORM_TRIANGLE) ? RECIP_WAVEFORM_TRIANGLE : RECIP_WAVEFORM_SINE;
    s_recip.time_s = 0.0f;

    reciprocation_apply_cmd_pos(center);

    ESP_LOGI(TAG,
             "started center=%0.6f amplitude=%0.6f frequency=%0.6f waveform=%s",
             s_recip.center,
             s_recip.amplitude,
             s_recip.frequency_hz,
             (s_recip.waveform == RECIP_WAVEFORM_TRIANGLE) ? "triangle" : "sine");

    return true;
}

void reciprocation_mode_abort(void)
{
    const bool was_active = s_recip.active;
    const float hold_pos = s_recip.last_cmd_pos;

    if (!was_active) {
        return;
    }

    memset(&s_recip, 0, sizeof(s_recip));
    cmd_vel = 0.0f;
    if (isfinite(hold_pos)) {
        cmd_pos = hold_pos;
    }
    set_cmds();

    ESP_LOGI(TAG, "stopped hold_pos=%0.6f", cmd_pos);
}

bool reciprocation_mode_is_active(void)
{
    return s_recip.active;
}

void reciprocation_mode_step(void)
{
    float step_dt;
    float period_s;
    float next_cmd_pos;

    if (!s_recip.active) {
        return;
    }

    if (reciprocation_is_blocked_by_exclusive_mode()) {
        ESP_LOGW(TAG, "stopped by exclusive calibration mode");
        reciprocation_mode_abort();
        return;
    }

    if (!isfinite(dt) || (dt == 0.0f)) {
        ESP_LOGW(TAG, "stopped by invalid dt");
        reciprocation_mode_abort();
        return;
    }

    next_cmd_pos = s_recip.center + (s_recip.amplitude * reciprocation_unit_wave(s_recip.time_s));
    reciprocation_apply_cmd_pos(next_cmd_pos);

    step_dt = fabsf(dt);
    if (step_dt < RECIP_MIN_DT_S) {
        step_dt = RECIP_MIN_DT_S;
    }

    s_recip.time_s += step_dt;
    period_s = 1.0f / s_recip.frequency_hz;
    if (s_recip.time_s >= period_s) {
        s_recip.time_s = fmodf(s_recip.time_s, period_s);
    }
}
