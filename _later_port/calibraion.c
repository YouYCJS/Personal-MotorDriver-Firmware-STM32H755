#include "charge.h"
#include "dab.h"
#include "reciprocation.h"
#include "resistance.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_console.h"
#include "esp_err.h"

static bool parse_float_arg(const char *text, float *out_value)
{
    char *end = NULL;
    float value = 0.0f;

    if ((text == NULL) || (out_value == NULL)) {
        return false;
    }

    value = strtof(text, &end);
    if ((end == text) || (*end != '\0')) {
        return false;
    }

    *out_value = value;
    return true;
}

static bool parse_int_arg(const char *text, int *out_value)
{
    char *end = NULL;
    long value = 0;

    if ((text == NULL) || (out_value == NULL)) {
        return false;
    }

    value = strtol(text, &end, 10);
    if ((end == text) || (*end != '\0')) {
        return false;
    }

    *out_value = (int)value;
    return true;
}

static int cmd_cal_resistance(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    if (!resistance_calibration_start_all()) {
        printf("resistance calibration is already running\n");
        return ESP_ERR_INVALID_STATE;
    }

    printf("resistance calibration started\n");
    return ESP_OK;
}

static int cmd_recip_start(int argc, char **argv)
{
    int base = 0;
    int arg_count = 0;
    float amplitude = 0.0f;
    float frequency_hz = 0.2f;
    float center = 0.0f;
    int waveform = 0;

    if (argc < 1) {
        printf("usage: recip_start <amplitude> [frequency_hz] [center] [waveform:0=sine,1=triangle]\n");
        return ESP_ERR_INVALID_ARG;
    }

    if ((argc > 0) && (strcmp(argv[0], "recip_start") == 0)) {
        base = 1;
    }

    arg_count = argc - base;
    if ((arg_count < 1) || (arg_count > 4)) {
        printf("usage: recip_start <amplitude> [frequency_hz] [center] [waveform:0=sine,1=triangle]\n");
        return ESP_ERR_INVALID_ARG;
    }

    if (!parse_float_arg(argv[base + 0], &amplitude) ||
        ((arg_count >= 2) && !parse_float_arg(argv[base + 1], &frequency_hz)) ||
        ((arg_count >= 3) && !parse_float_arg(argv[base + 2], &center)) ||
        ((arg_count >= 4) && !parse_int_arg(argv[base + 3], &waveform))) {
        printf("usage: recip_start <amplitude> [frequency_hz] [center] [waveform:0=sine,1=triangle]\n");
        return ESP_ERR_INVALID_ARG;
    }

    if (!reciprocation_mode_start(center, amplitude, frequency_hz, waveform)) {
        printf("reciprocation start failed\n");
        return ESP_ERR_INVALID_STATE;
    }

    printf("reciprocation started: center=%0.6f amplitude=%0.6f frequency_hz=%0.6f waveform=%d\n",
           center,
           amplitude,
           frequency_hz,
           waveform);
    return ESP_OK;
}

static int cmd_recip_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    reciprocation_mode_abort();
    printf("reciprocation stopped\n");
    return ESP_OK;
}

static int cmd_charge_start(int argc, char **argv)
{
    int base = 0;
    int stator_a_enable = 0;
    int stator_b_enable = 0;
    int mover_rectify_enable = 0;
    int mover_a_enable = 0;
    int mover_b_enable = 0;
    float amp_a = 0.0f;
    float freq_a = 0.0f;
    float amp_b = 0.0f;
    float freq_b = 0.0f;

    if (argc < 9) {
        printf("usage: charge_start <sa_on> <amp_a> <freq_a> <sb_on> <amp_b> <freq_b> <rectify_on> <ma_on> <mb_on>\n");
        return ESP_ERR_INVALID_ARG;
    }

    base = argc - 9;

    stator_a_enable = (int)strtol(argv[base + 0], NULL, 10);
    amp_a = strtof(argv[base + 1], NULL);
    freq_a = strtof(argv[base + 2], NULL);
    stator_b_enable = (int)strtol(argv[base + 3], NULL, 10);
    amp_b = strtof(argv[base + 4], NULL);
    freq_b = strtof(argv[base + 5], NULL);
    mover_rectify_enable = (int)strtol(argv[base + 6], NULL, 10);
    mover_a_enable = (int)strtol(argv[base + 7], NULL, 10);
    mover_b_enable = (int)strtol(argv[base + 8], NULL, 10);

    if (!charge_mode_start(stator_a_enable != 0,
                           amp_a,
                           freq_a,
                           stator_b_enable != 0,
                           amp_b,
                           freq_b,
                           mover_rectify_enable != 0,
                           mover_a_enable != 0,
                           mover_b_enable != 0)) {
        printf("charge mode start failed\n");
        return ESP_ERR_INVALID_STATE;
    }

    printf("charge mode started: sa=%d amp_a=%0.3f freq_a=%0.3f sb=%d amp_b=%0.3f freq_b=%0.3f rectify=%d ma=%d mb=%d\n",
           stator_a_enable, amp_a, freq_a,
           stator_b_enable, amp_b, freq_b,
           mover_rectify_enable, mover_a_enable, mover_b_enable);
    return ESP_OK;
}

static int cmd_charge_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    charge_mode_abort();
    printf("charge mode stopped\n");
    return ESP_OK;
}

static int cmd_dab_start(int argc, char **argv)
{
    int base = 0;
    int stator_a_enable = 0;
    int stator_b_enable = 0;
    int mover_a_enable = 0;
    int mover_b_enable = 0;
    float amp_s = 0.0f;
    float amp_m = 0.0f;
    float freq = 0.0f;
    float phase_deg = 0.0f;

    if (argc < 8) {
        printf("usage: dab_start <sa_on> <sb_on> <ma_on> <mb_on> <amp_s> <amp_m> <freq> <phase_deg>\n");
        return ESP_ERR_INVALID_ARG;
    }

    base = argc - 8;

    stator_a_enable = (int)strtol(argv[base + 0], NULL, 10);
    stator_b_enable = (int)strtol(argv[base + 1], NULL, 10);
    mover_a_enable = (int)strtol(argv[base + 2], NULL, 10);
    mover_b_enable = (int)strtol(argv[base + 3], NULL, 10);
    amp_s = strtof(argv[base + 4], NULL);
    amp_m = strtof(argv[base + 5], NULL);
    freq = strtof(argv[base + 6], NULL);
    phase_deg = strtof(argv[base + 7], NULL);

    if (!dab_mode_start(stator_a_enable != 0,
                        stator_b_enable != 0,
                        mover_a_enable != 0,
                        mover_b_enable != 0,
                        amp_s,
                        amp_m,
                        freq,
                        phase_deg)) {
        printf("dab mode start failed\n");
        return ESP_ERR_INVALID_STATE;
    }

    printf("dab mode started: sa=%d sb=%d ma=%d mb=%d amp_s=%0.3f amp_m=%0.3f freq=%0.3f phase_deg=%0.3f\n",
           stator_a_enable, stator_b_enable,
           mover_a_enable, mover_b_enable,
           amp_s, amp_m, freq, phase_deg);
    return ESP_OK;
}

static int cmd_dab_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    dab_mode_abort();
    printf("dab mode stopped\n");
    return ESP_OK;
}

void register_calibration(void)
{
    const esp_console_cmd_t cmd = {
        .command = "cal_resistance",
        .help = "Run +/-V_Bat resistance calibration for all four coils",
        .hint = NULL,
        .func = &cmd_cal_resistance,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));

    const esp_console_cmd_t recip_start_cmd = {
        .command = "recip_start",
        .help = "Run reciprocating cmd_pos mode: recip_start <amplitude> [frequency_hz] [center] [waveform:0=sine,1=triangle]",
        .hint = NULL,
        .func = &cmd_recip_start,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&recip_start_cmd));

    const esp_console_cmd_t recip_stop_cmd = {
        .command = "recip_stop",
        .help = "Stop reciprocating cmd_pos mode",
        .hint = NULL,
        .func = &cmd_recip_stop,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&recip_stop_cmd));

    const esp_console_cmd_t charge_start_cmd = {
        .command = "charge_start",
        .help = "Run charge mode: charge_start <sa_on> <amp_a> <freq_a> <sb_on> <amp_b> <freq_b> <rectify_on> <ma_on> <mb_on>",
        .hint = NULL,
        .func = &cmd_charge_start,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&charge_start_cmd));

    const esp_console_cmd_t charge_stop_cmd = {
        .command = "charge_stop",
        .help = "Stop stator A/B charge mode",
        .hint = NULL,
        .func = &cmd_charge_stop,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&charge_stop_cmd));

    const esp_console_cmd_t dab_start_cmd = {
        .command = "dab_start",
        .help = "Run DAB mode: dab_start <sa_on> <sb_on> <ma_on> <mb_on> <amp_s> <amp_m> <freq> <phase_deg>",
        .hint = NULL,
        .func = &cmd_dab_start,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&dab_start_cmd));

    const esp_console_cmd_t dab_stop_cmd = {
        .command = "dab_stop",
        .help = "Stop DAB mode",
        .hint = NULL,
        .func = &cmd_dab_stop,
        .argtable = NULL,
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&dab_stop_cmd));
}
