#include "dappem_global.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"

static const char *TAG = "dappem_global";

#define DAPPEM_RESOLVER_SNAPSHOT_DEPTH 16U

static portMUX_TYPE s_resolver_snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_resolver_stream_mux = portMUX_INITIALIZER_UNLOCKED;
static dapp_resolver_snapshot_t s_resolver_snapshots[DAPPEM_RESOLVER_SNAPSHOT_DEPTH] = {0};
static uint32_t s_resolver_snapshot_write_seq = 0;
static uint32_t s_resolver_snapshot_read_seq = 0;

static float safe_inv(float v)
{
    return (fabsf(v) < 1.0e-9f) ? 0.0f : (1.0f / v);
}

static void dappem_refresh_drive_terms(void);
static void dappem_refresh_configs(void);
static void dappem_init_filters(void);
static void dappem_init_hbridges(void);

int s_n_p = S_N_P;
int m_n_p = M_N_P;

SemaphoreHandle_t console_mutex = NULL;
SemaphoreHandle_t data_rdy_sem = NULL;
SemaphoreHandle_t control_mutex __attribute__((weak)) = NULL;

int hb_loop_count __attribute__((weak)) = 0;
int cntl_run_sum = 0;
int cntl_max_dif = 0;
int k_tics = 0;
int hb_buf_wptr = 0;
int resolver_i_src = DAPPEM_RESOLVER_I_SRC_ADC;

bool INIT = false;
float ON = 1.0f;
float OFF = 0.0f;
float IDLE = 1.0f;
char *ENCODER = "mwResolver";

float dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f;
float dt_i = 4000.0f;

float P_pos = 0.4f;
float I_pos = 0.0f;
float P_vel = 2.0f;
float I_vel = 0.0f;

float p_cntl = 0.0f;
float v_cntl = 0.0f;
float p_err = 0.0f;
float v_err = 0.0f;

float cmd_pos = 0.0f;
float cmd_vel = 0.0f;
float x_offset = 0.0f;
float ang_offset = 0.0f;
float f_ext = 0.0f;

float freq_s = 50.0f;
float freq_m = 50.0f;
float ang_s = 0.0f;
float ang_m = 0.0f;
float w_s = 0.0f;
float w_m = 0.0f;
float delta_s = 0.0f;
float delta_m = 0.0f;
float x_sensor = 0.0f;
float x_dot_sensor = 0.0f;
float am = 0.0f;
float v_ang = 0.0f;
float phase_cntl = 0.0f;
float Phase_ = 0.0f;
float PHASE = 0.0f;

float gamma_ = 0.5f;

float V_Bat = 48.0f;
float R_airgap = 0.05f;

// float l_stator = 0.001f;
float l_stator = 0.014f;
// float r_stator = 0.09f;
float r_stator = 1.11f;
float s_coupling = 0.9f;
float HB_th_s = 0.0125f;
float HB_P_s = 0.9f;
float HB_max_slope_s = 3428.5715f;

float l_mover = 0.014f;
// float l_mover = 0.009f;
// float r_mover = 0.45f;
float r_mover = 1.11f;
float HB_th_m = 0.0125f;
float HB_P_m = 0.9f;
float HB_max_slope_m = 3428.5715f;

float c_coupling = 0.65f;

float mass = 5.0f;
float fric = 1.0f;
float sprn = 0.0f;

float i_max_s = 250.0f;
float i_max_m = 250.0f;
float i_amp_s = 10.0f;
float i_amp_m = 10.0f;
float amp_s = 0.0f;
float amp_m = 0.0f;
float f_max = 0.0f;

float A_MAT[2][2] = {
    {-0.2f, -0.0f},
    {1.0f, 0.0f},
};
float B_MAT[2] = {0.2f, 0.0f};
float x_VEC[2] = {0.0f, 0.0f};
float x_dot_VEC[2] = {0.0f, 0.0f};

float L_S_MAT[S_N_P][S_N_P] = {
    {0.007f, 0.0f},
    {0.0f, 0.007f},
};
float R_S_MAT[S_N_P][S_N_P] = {
    {1.11f, 0.0f},
    {0.0f, 1.11f},
};

float I_S_VEC[S_N_P] = {0.0f, 0.0f};
float I_S_dot_VEC[S_N_P] = {0.0f, 0.0f};
float I_S_old_VEC[S_N_P] = {0.0f, 0.0f};
float I_S_dot_old_VEC[S_N_P] = {0.0f, 0.0f};
float V_S_VEC[S_N_P] = {0.0f, 0.0f};
float VS_S_VEC[S_N_P] = {0.0f, 0.0f};
float VS_S_prev_VEC[S_N_P] = {0.0f, 0.0f};

float L_M_MAT[M_N_P][M_N_P] = {
    {0.007f, 0.0f},
    {0.0f, 0.007f},
};
float R_M_MAT[M_N_P][M_N_P] = {
    {1.11f, 0.0f},
    {0.0f, 1.11f},
};

float I_M_VEC[M_N_P] = {0.0f, 0.0f};
float I_M_dot_VEC[M_N_P] = {0.0f, 0.0f};
float I_M_old_VEC[M_N_P] = {0.0f, 0.0f};
float I_M_dot_old_VEC[M_N_P] = {0.0f, 0.0f};
float V_M_VEC[M_N_P] = {0.0f, 0.0f};
float VS_M_VEC[M_N_P] = {0.0f, 0.0f};
float VS_M_prev_VEC[M_N_P] = {0.0f, 0.0f};

float M_MAT[S_N_P][M_N_P] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
float F_MAT[S_N_P][M_N_P] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
float LPM_I_SS_MAT[S_N_P][M_N_P] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
float LPM_I_MM_MAT[S_N_P][M_N_P] = {{0.0f, 0.0f}, {0.0f, 0.0f}};
float LPM_I_SM_MAT[S_N_P][M_N_P] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

float I_S_ref_VEC[S_N_P] = {0.0f, 0.0f};
float I_S_ref_dot_VEC[S_N_P] = {0.0f, 0.0f};
float I_S_ref_old_VEC[S_N_P] = {0.0f, 0.0f};
float I_M_ref_VEC[M_N_P] = {0.0f, 0.0f};
float I_M_ref_dot_VEC[M_N_P] = {0.0f, 0.0f};
float I_M_ref_old_VEC[M_N_P] = {0.0f, 0.0f};

float Phi_SS_VEC[S_N_P] = {0.0f, 0.0f};
float Phi_MM_VEC[M_N_P] = {0.0f, 0.0f};
float Phi_SM_VEC[S_N_P] = {0.0f, 0.0f};
float Phi_MS_VEC[M_N_P] = {0.0f, 0.0f};

float f_EM = 0.0f;
float f_EM_ = 0.0f;

float x_hat_s = 0.0f;
float x_hat_s_dot = 0.0f;
float x_hat_m = 0.0f;
float x_hat_m_dot = 0.0f;
float x_hat_s_old = 0.0f;
float x_hat_m_old = 0.0f;

float cmd_VEC[2] = {0.0f, 0.0f};

char ssid[16] = "";  /* 업로드용으로 비움 */
char pwd[16] = "";   /* 업로드용으로 비움 */

float adc_max_current = 30.0f;
float adc_zero_12bit = 2048.0f;
float adc_gain_stator[2] = {0.014648438f, 0.014648438f};
float adc_gain_mover[2] = {0.014648438f, 0.014648438f};
float adc_stator[2] = {0.0f, 0.0f};
float adc_mover[2] = {0.0f, 0.0f};
float adc_stator_old[2] = {0.0f, 0.0f};
float adc_mover_old[2] = {0.0f, 0.0f};
float adc_bias_stator[2] = {2048.0f, 2048.0f};
float adc_bias_mover[2] = {2048.0f, 2048.0f};

int16_t adc_sim_stator[S_N_P] = {0, 0};
int16_t adc_sim_mover[M_N_P] = {0, 0};

uint8_t HB_state[DAPPEM_HB_STATE_BUF_SIZE] = {0};
float VS_B[DAPPEM_HB_STATE_BUF_SIZE][4] = {{0.0f}};

dapp_data_16_t DAPP_DATA = {
    .n_samples = DAPPEM_DATA_SAMPLES,
    .r_idx = 0,
    .w_idx = 0,
};

dapp_resolver_data_t DAPP_RESOLVER_DATA = {
    .n_samples = DAPPEM_DATA_SAMPLES,
    .r_idx = 0,
    .w_idx = 0,
};

dappem_model_t g_dappem_model = {0};
dappem_runtime_t g_dappem_runtime = {0};

static void dappem_fill_resolver_snapshot_currents(dapp_resolver_snapshot_t *slot)
{
    if (slot == NULL) {
        return;
    }

    if (resolver_i_src == DAPPEM_RESOLVER_I_SRC_MODEL) {
        slot->adc_stator[0] = I_S_VEC[0];
        slot->adc_stator[1] = I_S_VEC[1];
        slot->adc_mover[0] = I_M_VEC[0];
        slot->adc_mover[1] = I_M_VEC[1];
        slot->adc_stator_old[0] = I_S_old_VEC[0];
        slot->adc_stator_old[1] = I_S_old_VEC[1];
        slot->adc_mover_old[0] = I_M_old_VEC[0];
        slot->adc_mover_old[1] = I_M_old_VEC[1];
        return;
    }

    slot->adc_stator[0] = adc_stator[0];
    slot->adc_stator[1] = adc_stator[1];
    slot->adc_mover[0] = adc_mover[0];
    slot->adc_mover[1] = adc_mover[1];
    slot->adc_stator_old[0] = adc_stator_old[0];
    slot->adc_stator_old[1] = adc_stator_old[1];
    slot->adc_mover_old[0] = adc_mover_old[0];
    slot->adc_mover_old[1] = adc_mover_old[1];
}

static void dappem_fill_resolver_snapshot_voltages(dapp_resolver_snapshot_t *slot)
{
    if (slot == NULL) {
        return;
    }

    if (resolver_i_src == DAPPEM_RESOLVER_I_SRC_MODEL) {
        slot->vs_s[0] = VS_S_prev_VEC[0];
        slot->vs_s[1] = VS_S_prev_VEC[1];
        slot->vs_m[0] = VS_M_prev_VEC[0];
        slot->vs_m[1] = VS_M_prev_VEC[1];
        return;
    }

    slot->vs_s[0] = VS_S_VEC[0];
    slot->vs_s[1] = VS_S_VEC[1];
    slot->vs_m[0] = VS_M_VEC[0];
    slot->vs_m[1] = VS_M_VEC[1];
}

void dappem_update_cycle_adc_snapshot(const float measured_packed[4])
{
    if (measured_packed == NULL) {
        return;
    }

    adc_mover_old[0] = adc_mover[0];
    adc_mover_old[1] = adc_mover[1];
    adc_stator_old[0] = adc_stator[0];
    adc_stator_old[1] = adc_stator[1];

    // measured_packed logical order:
    // [MOVER_A, MOVER_B, STATOR_A, STATOR_B]
    adc_mover[0] = measured_packed[0];
    adc_mover[1] = measured_packed[1];
    adc_stator[0] = measured_packed[2];
    adc_stator[1] = measured_packed[3];
}

void dappem_publish_resolver_snapshot(uint32_t cycle_id)
{
    dapp_resolver_snapshot_t *slot = NULL;

    portENTER_CRITICAL(&s_resolver_snapshot_mux);

    if ((s_resolver_snapshot_write_seq - s_resolver_snapshot_read_seq) >= DAPPEM_RESOLVER_SNAPSHOT_DEPTH) {
        s_resolver_snapshot_read_seq = s_resolver_snapshot_write_seq - (DAPPEM_RESOLVER_SNAPSHOT_DEPTH - 1U);
    }

    slot = &s_resolver_snapshots[s_resolver_snapshot_write_seq % DAPPEM_RESOLVER_SNAPSHOT_DEPTH];
    dappem_fill_resolver_snapshot_currents(slot);
    dappem_fill_resolver_snapshot_voltages(slot);
    slot->cycle_id = cycle_id;
    s_resolver_snapshot_write_seq++;

    portEXIT_CRITICAL(&s_resolver_snapshot_mux);
}

bool dappem_take_resolver_snapshot(dapp_resolver_snapshot_t *out_snapshot)
{
    bool has_snapshot = false;

    if (out_snapshot == NULL) {
        return false;
    }

    portENTER_CRITICAL(&s_resolver_snapshot_mux);

    if (s_resolver_snapshot_read_seq < s_resolver_snapshot_write_seq) {
        *out_snapshot = s_resolver_snapshots[s_resolver_snapshot_read_seq % DAPPEM_RESOLVER_SNAPSHOT_DEPTH];
        s_resolver_snapshot_read_seq++;
        has_snapshot = true;
    }

    portEXIT_CRITICAL(&s_resolver_snapshot_mux);
    return has_snapshot;
}

void dappem_reset_resolver_snapshot_queue(void)
{
    portENTER_CRITICAL(&s_resolver_snapshot_mux);
    s_resolver_snapshot_write_seq = 0;
    s_resolver_snapshot_read_seq = 0;
    memset(s_resolver_snapshots, 0, sizeof(s_resolver_snapshots));
    portEXIT_CRITICAL(&s_resolver_snapshot_mux);
}

void dappem_reset_resolver_pipeline(void)
{
    dappem_reset_resolver_snapshot_queue();

    portENTER_CRITICAL(&s_resolver_stream_mux);
    DAPP_RESOLVER_DATA.r_idx = 0;
    DAPP_RESOLVER_DATA.w_idx = 0;
    memset(DAPP_RESOLVER_DATA.samples, 0, sizeof(DAPP_RESOLVER_DATA.samples));
    portEXIT_CRITICAL(&s_resolver_stream_mux);

    x_hat_s = 0.0f;
    x_hat_s_dot = 0.0f;
    x_hat_m = 0.0f;
    x_hat_m_dot = 0.0f;
    x_hat_s_old = 0.0f;
    x_hat_m_old = 0.0f;

    ESP_LOGI(TAG,
             "resolver current source=%s",
             (resolver_i_src == DAPPEM_RESOLVER_I_SRC_MODEL) ? "model" : "adc");
}

void dappem_append_resolver_estimate(float pos, float vel)
{
    int next_w_idx;

    portENTER_CRITICAL(&s_resolver_stream_mux);

    next_w_idx = DAPP_RESOLVER_DATA.w_idx;
    DAPP_RESOLVER_DATA.samples[next_w_idx].pos = pos;
    DAPP_RESOLVER_DATA.samples[next_w_idx].vel = vel;

    next_w_idx = (next_w_idx + 1) % DAPP_RESOLVER_DATA.n_samples;
    DAPP_RESOLVER_DATA.w_idx = next_w_idx;

    if (next_w_idx == DAPP_RESOLVER_DATA.r_idx) {
        DAPP_RESOLVER_DATA.r_idx = (DAPP_RESOLVER_DATA.r_idx + 1) % DAPP_RESOLVER_DATA.n_samples;
    }

    portEXIT_CRITICAL(&s_resolver_stream_mux);
}

int dappem_take_resolver_estimate_batch(dapp_resolver_sample_t *out_samples, int max_samples)
{
    int count = 0;

    if ((out_samples == NULL) || (max_samples <= 0)) {
        return 0;
    }

    portENTER_CRITICAL(&s_resolver_stream_mux);

    while ((count < max_samples) && (DAPP_RESOLVER_DATA.r_idx != DAPP_RESOLVER_DATA.w_idx)) {
        out_samples[count] = DAPP_RESOLVER_DATA.samples[DAPP_RESOLVER_DATA.r_idx];
        DAPP_RESOLVER_DATA.r_idx = (DAPP_RESOLVER_DATA.r_idx + 1) % DAPP_RESOLVER_DATA.n_samples;
        count++;
    }

    portEXIT_CRITICAL(&s_resolver_stream_mux);
    return count;
}

mLoad_config_t mLoad_conf = {
    .mass = 5.0f,
    .fric = 1.0f,
    .k_spr = 0.0f,
    .f_EXT = 0.0f,
    .A_MAT = (float *)A_MAT,
    .B_MAT = (float *)B_MAT,
    .x_VEC = (float *)x_VEC,
    .x_dot_VEC = (float *)x_dot_VEC,
};

phaseCoil_config_t stator_conf = {
    .n_ph = S_N_P,
    // .n_slots = 24,
    .n_slots = 36,
    .type = 1,
    // .r_airgap = 0.03f,
    .r_airgap = 0.05f,
    .s_coupling = 0.9f,
    .ConfigCoil = {
        {
            .l = 0.007f,
            .r = 1.11f,
            .I = &I_S_VEC[0],
            .I_dot = &I_S_dot_VEC[0],
            .V = &V_S_VEC[0],
            .VS = &VS_S_VEC[0],
            .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
            .adc_chan = 3,
            .HB_config = {
                .V_B = 48.0f,
                .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
                .th = 0.0125f,
                .P = 0.9f,
                .max_slope = 3428.5715f,
                .adc_chan = 3,
                .gpio_l = STATOR_A_PWML,
                .gpio_r = STATOR_A_PWMR,
            },
        },
        {
            .l = 0.007f,
            .r = 1.11f,
            .I = &I_S_VEC[1],
            .I_dot = &I_S_dot_VEC[1],
            .V = &V_S_VEC[1],
            .VS = &VS_S_VEC[1],
            .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
            .adc_chan = 4,
            .HB_config = {
                .V_B = 48.0f,
                .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
                .th = 0.0125f,
                .P = 0.9f,
                .max_slope = 3428.5715f,
                .adc_chan = 4,
                .gpio_l = STATOR_B_PWML,
                .gpio_r = STATOR_B_PWMR,
            },
        },
    },
    .L_MAT = (float *)L_S_MAT,
    .R_MAT = (float *)R_S_MAT,
    .I_VEC = (float *)I_S_VEC,
    .I_dot_VEC = (float *)I_S_dot_VEC,
    .V_VEC = (float *)V_S_VEC,
    .VS_VEC = (float *)VS_S_VEC,
};

phaseCoil_config_t mover_conf = {
    .n_ph = M_N_P,
    // .n_slots = 24,
    .n_slots = 36,
    .type = 1,
    // .r_airgap = 0.03f,
    .r_airgap = 0.05f,
    .s_coupling = 0.9f,
    .ConfigCoil = {
        {
            .l = 0.007f,
            .r = 1.11f,
            .I = &I_M_VEC[0],
            .I_dot = &I_M_dot_VEC[0],
            .V = &V_M_VEC[0],
            .VS = &VS_M_VEC[0],
            .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
            .adc_chan = 5,
            .HB_config = {
                .V_B = 48.0f,
                .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
                .th = 0.0125f,
                .P = 0.9f,
                .max_slope = 3428.5715f,
                .adc_chan = 5,
                .gpio_l = MOVER_A_PWML,
                .gpio_r = MOVER_A_PWMR,
            },
        },
        {
            .l = 0.007f,
            .r = 1.11f,
            .I = &I_M_VEC[1],
            .I_dot = &I_M_dot_VEC[1],
            .V = &V_M_VEC[1],
            .VS = &VS_M_VEC[1],
            .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
            .adc_chan = 6,
            .HB_config = {
                .V_B = 48.0f,
                .dt = (float)DAPPEM_TIMER_USEC * 1.0e-6f,
                .th = 0.0125f,
                .P = 0.9f,
                .max_slope = 3428.5715f,
                .adc_chan = 6,
                .gpio_l = MOVER_B_PWML,
                .gpio_r = MOVER_B_PWMR,
            },
        },
    },
    .L_MAT = (float *)L_M_MAT,
    .R_MAT = (float *)R_M_MAT,
    .I_VEC = (float *)I_M_VEC,
    .I_dot_VEC = (float *)I_M_dot_VEC,
    .V_VEC = (float *)V_M_VEC,
    .VS_VEC = (float *)VS_M_VEC,
};

dapp_config_t myDAPP_config = {
    .StatorConf = &stator_conf,
    .MoverConf = &mover_conf,
    .MLoadConf = &mLoad_conf,
    .c_coupling = 0.65f,
    .L_S_MAT = (float *)L_S_MAT,
    .R_S_MAT = (float *)R_S_MAT,
    .I_S_VEC = (float *)I_S_VEC,
    .I_S_dot_VEC = (float *)I_S_dot_VEC,
    .V_S_VEC = (float *)V_S_VEC,
    .VS_S_VEC = (float *)VS_S_VEC,
    .L_M_MAT = (float *)L_M_MAT,
    .R_M_MAT = (float *)R_M_MAT,
    .I_M_VEC = (float *)I_M_VEC,
    .I_M_dot_VEC = (float *)I_M_dot_VEC,
    .V_M_VEC = (float *)V_M_VEC,
    .VS_M_VEC = (float *)VS_M_VEC,
    .M_MAT = (float *)M_MAT,
    .F_MAT = (float *)F_MAT,
    .LPM_I_SS_MAT = (float *)LPM_I_SS_MAT,
    .LPM_I_MM_MAT = (float *)LPM_I_MM_MAT,
    .LPM_I_SM_MAT = (float *)LPM_I_SM_MAT,
    .cmd_VEC = (float *)cmd_VEC,
};

dappHandle myDAPP = NULL;
void *pDappConf = &myDAPP_config;
void *pStatorConf = &stator_conf;
void *pMoverConf = &mover_conf;
void *pMLoadConf = &mLoad_conf;

static const dapp_config_t *dappem_resolve_config(const void *cfg)
{
    return (cfg != NULL) ? (const dapp_config_t *)cfg : &myDAPP_config;
}

static void dappem_log_mload_conf(const mLoad_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }

    ESP_LOGI(__func__, "mLoad: mass=%f fric=%f sprn=%f", cfg->mass, cfg->fric, cfg->k_spr);
    ESP_LOGI(__func__, "A_MAT: %f %f %f %f, B_MAT: %f %f",
             cfg->A_MAT[0], cfg->A_MAT[1], cfg->A_MAT[2], cfg->A_MAT[3],
             cfg->B_MAT[0], cfg->B_MAT[1]);
}

static void dappem_log_phase_coil_conf(const phaseCoil_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }

    ESP_LOGI(__func__, ".type=%i .r_airgap=%f .n_slots=%i .n_ph=%i",
             cfg->type, cfg->r_airgap, cfg->n_slots, cfg->n_ph);

    for (int k = 0; k < cfg->n_ph; ++k) {
        const inductor_config_t *coil = &cfg->ConfigCoil[k];
        const hb_config_t *hb_cfg = &coil->HB_config;

        ESP_LOGI(__func__, "ConfigCoil[%i]={.l=%f .r=%f}", k, coil->l, coil->r);
        ESP_LOGI(__func__,
                 ".HB_config={.V_B=%f .th=%f .P=%f .adc_chan=%i .gpio_l=%i .gpio_r=%i}",
                 hb_cfg->V_B, hb_cfg->th, hb_cfg->P, hb_cfg->adc_chan,
                 hb_cfg->gpio_l, hb_cfg->gpio_r);
    }

    ESP_LOGI(__func__, "L_MAT: %f %f %f %f, R_MAT: %f %f %f %f",
             cfg->L_MAT[0], cfg->L_MAT[1], cfg->L_MAT[2], cfg->L_MAT[3],
             cfg->R_MAT[0], cfg->R_MAT[1], cfg->R_MAT[2], cfg->R_MAT[3]);
}

void get_mLoad_conf(void *pD, void *p)
{
    (void)p;
    const dapp_config_t *cfg = dappem_resolve_config(pD);
    dappem_log_mload_conf(cfg->MLoadConf);
}

void get_stator_conf(void *pD, void *p)
{
    (void)p;
    const dapp_config_t *cfg = dappem_resolve_config(pD);
    dappem_log_phase_coil_conf(cfg->StatorConf);
}

void get_mover_conf(void *pD, void *p)
{
    (void)p;
    const dapp_config_t *cfg = dappem_resolve_config(pD);
    dappem_log_phase_coil_conf(cfg->MoverConf);
}

void get_dapp_conf(void *pD, void *p)
{
    (void)p;
    const dapp_config_t *cfg = dappem_resolve_config(pD);

    if (cfg == NULL) {
        return;
    }

    ESP_LOGI(__func__, "**** begin get_dapp_conf() ******");
    ESP_LOGI(__func__, "**** mLoad_conf ****");
    dappem_log_mload_conf(cfg->MLoadConf);
    ESP_LOGI(__func__, "**** stator_conf ****");
    dappem_log_phase_coil_conf(cfg->StatorConf);
    ESP_LOGI(__func__, "**** mover_conf ****");
    dappem_log_phase_coil_conf(cfg->MoverConf);
    ESP_LOGI(__func__, "**** interaction matrices ****");
    ESP_LOGI(__func__, "c_coupling: %f", cfg->c_coupling);
    ESP_LOGI(__func__, "M_MAT: %f %f %f %f",
             cfg->M_MAT[0], cfg->M_MAT[1], cfg->M_MAT[2], cfg->M_MAT[3]);
    ESP_LOGI(__func__, "F_MAT: %f %f %f %f",
             cfg->F_MAT[0], cfg->F_MAT[1], cfg->F_MAT[2], cfg->F_MAT[3]);
    ESP_LOGI(__func__, "**** end get_dapp_conf() ******");
}

void c_lock(int wait_ticks)
{
    if (console_mutex == NULL) {
        return;
    }
    xSemaphoreTake(console_mutex, (wait_ticks < 0) ? portMAX_DELAY : (TickType_t)wait_ticks);
}

void c_unlock(void)
{
    if (console_mutex != NULL) {
        xSemaphoreGive(console_mutex);
    }
}

static void dappem_refresh_drive_terms(void)
{
    cmd_VEC[0] = cmd_vel;
    cmd_VEC[1] = cmd_pos;

    dt_i = safe_inv(dt);
    w_s = 2.0f * 3.1415926535f * freq_s;
    w_m = 2.0f * 3.1415926535f * freq_m;
    delta_s = w_s * dt;
    delta_m = w_m * dt;
}

static void dappem_refresh_configs(void)
{
    s_n_p = S_N_P;
    m_n_p = M_N_P;

    mLoad_conf.mass = mass;
    mLoad_conf.fric = fric;
    mLoad_conf.k_spr = sprn;
    mLoad_conf.f_EXT = f_ext;

    HB_max_slope_s = 0.5f * V_Bat * safe_inv(l_stator);
    HB_max_slope_m = 0.5f * V_Bat * safe_inv(l_mover);

    stator_conf.n_ph = s_n_p;
    stator_conf.r_airgap = R_airgap;
    stator_conf.s_coupling = s_coupling;
    mover_conf.n_ph = m_n_p;
    mover_conf.r_airgap = R_airgap;
    mover_conf.s_coupling = s_coupling;

    stator_conf.ConfigCoil[0].l = l_stator;
    stator_conf.ConfigCoil[0].r = r_stator;
    stator_conf.ConfigCoil[0].dt = dt;
    stator_conf.ConfigCoil[0].HB_config.V_B = V_Bat;
    stator_conf.ConfigCoil[0].HB_config.dt = dt;
    stator_conf.ConfigCoil[0].HB_config.th = HB_th_s;
    stator_conf.ConfigCoil[0].HB_config.P = HB_P_s;
    stator_conf.ConfigCoil[0].HB_config.max_slope = HB_max_slope_s;

    stator_conf.ConfigCoil[1].l = l_stator;
    stator_conf.ConfigCoil[1].r = r_stator;
    stator_conf.ConfigCoil[1].dt = dt;
    stator_conf.ConfigCoil[1].HB_config.V_B = V_Bat;
    stator_conf.ConfigCoil[1].HB_config.dt = dt;
    stator_conf.ConfigCoil[1].HB_config.th = HB_th_s;
    stator_conf.ConfigCoil[1].HB_config.P = HB_P_s;
    stator_conf.ConfigCoil[1].HB_config.max_slope = HB_max_slope_s;

    mover_conf.ConfigCoil[0].l = l_mover;
    mover_conf.ConfigCoil[0].r = r_mover;
    mover_conf.ConfigCoil[0].dt = dt;
    mover_conf.ConfigCoil[0].HB_config.V_B = V_Bat;
    mover_conf.ConfigCoil[0].HB_config.dt = dt;
    mover_conf.ConfigCoil[0].HB_config.th = HB_th_m;
    mover_conf.ConfigCoil[0].HB_config.P = HB_P_m;
    mover_conf.ConfigCoil[0].HB_config.max_slope = HB_max_slope_m;

    mover_conf.ConfigCoil[1].l = l_mover;
    mover_conf.ConfigCoil[1].r = r_mover;
    mover_conf.ConfigCoil[1].dt = dt;
    mover_conf.ConfigCoil[1].HB_config.V_B = V_Bat;
    mover_conf.ConfigCoil[1].HB_config.dt = dt;
    mover_conf.ConfigCoil[1].HB_config.th = HB_th_m;
    mover_conf.ConfigCoil[1].HB_config.P = HB_P_m;
    mover_conf.ConfigCoil[1].HB_config.max_slope = HB_max_slope_m;

    myDAPP_config.c_coupling = c_coupling;
}

static void dappem_init_filters(void)
{
    int i;

    for (i = 0; i < S_N_P; ++i) {
        if (g_dappem_runtime.ph_avg_s[i] != NULL) {
            iir_destroy(g_dappem_runtime.ph_avg_s[i]);
        }
        if (g_dappem_runtime.p_avg_s[i] != NULL) {
            iir_destroy(g_dappem_runtime.p_avg_s[i]);
        }
        g_dappem_runtime.ph_avg_s[i] = iir_create_with_params_id(0.095f, 0.105f, (hbridgeString)"ph_s");
        g_dappem_runtime.p_avg_s[i] = iir_create_with_params_id(0.095f, 0.105f, (hbridgeString)"pv_s");
    }

    for (i = 0; i < M_N_P; ++i) {
        if (g_dappem_runtime.ph_avg_m[i] != NULL) {
            iir_destroy(g_dappem_runtime.ph_avg_m[i]);
        }
        if (g_dappem_runtime.p_avg_m[i] != NULL) {
            iir_destroy(g_dappem_runtime.p_avg_m[i]);
        }
        g_dappem_runtime.ph_avg_m[i] = iir_create_with_params_id(0.095f, 0.105f, (hbridgeString)"ph_m");
        g_dappem_runtime.p_avg_m[i] = iir_create_with_params_id(0.095f, 0.105f, (hbridgeString)"pv_m");
    }

    if (g_dappem_runtime.x_avg_s != NULL) {
        mAvg_destroy(g_dappem_runtime.x_avg_s);
    }
    if (g_dappem_runtime.x_avg_m != NULL) {
        mAvg_destroy(g_dappem_runtime.x_avg_m);
    }
    g_dappem_runtime.x_avg_s = mAvg_create_with_size_id(8, (hbridgeString)"x_avg_s");
    g_dappem_runtime.x_avg_m = mAvg_create_with_size_id(8, (hbridgeString)"x_avg_m");
}

static void dappem_init_hbridges(void)
{
    if (g_dappem_runtime.hb_stator[0] == NULL) {
        g_dappem_runtime.hb_stator[0] = HBridge_create_with_config_id(&stator_conf.ConfigCoil[0].HB_config, (hbridgeString)"hb_sa");
    } else {
        HBridge_set(g_dappem_runtime.hb_stator[0], &stator_conf.ConfigCoil[0].HB_config);
    }

    if (g_dappem_runtime.hb_stator[1] == NULL) {
        g_dappem_runtime.hb_stator[1] = HBridge_create_with_config_id(&stator_conf.ConfigCoil[1].HB_config, (hbridgeString)"hb_sb");
    } else {
        HBridge_set(g_dappem_runtime.hb_stator[1], &stator_conf.ConfigCoil[1].HB_config);
    }

    if (g_dappem_runtime.hb_mover[0] == NULL) {
        g_dappem_runtime.hb_mover[0] = HBridge_create_with_config_id(&mover_conf.ConfigCoil[0].HB_config, (hbridgeString)"hb_ma");
    } else {
        HBridge_set(g_dappem_runtime.hb_mover[0], &mover_conf.ConfigCoil[0].HB_config);
    }

    if (g_dappem_runtime.hb_mover[1] == NULL) {
        g_dappem_runtime.hb_mover[1] = HBridge_create_with_config_id(&mover_conf.ConfigCoil[1].HB_config, (hbridgeString)"hb_mb");
    } else {
        HBridge_set(g_dappem_runtime.hb_mover[1], &mover_conf.ConfigCoil[1].HB_config);
    }
}

void dappem_recompute_model(void)
{
    float n_pp = (float)(stator_conf.n_slots / (2 * ((stator_conf.n_ph == 0) ? 1 : stator_conf.n_ph)));

    dappem_refresh_configs();

    A_MAT[0][0] = -fric * safe_inv(mass);
    A_MAT[0][1] = -sprn * safe_inv(mass);
    A_MAT[1][0] = 1.0f;
    A_MAT[1][1] = 0.0f;
    B_MAT[0] = safe_inv(mass);
    B_MAT[1] = 0.0f;

    L_S_MAT[0][0] = l_stator;
    L_S_MAT[0][1] = 0.0f;
    L_S_MAT[1][0] = 0.0f;
    L_S_MAT[1][1] = l_stator;

    R_S_MAT[0][0] = r_stator;
    R_S_MAT[0][1] = 0.0f;
    R_S_MAT[1][0] = 0.0f;
    R_S_MAT[1][1] = r_stator;

    L_M_MAT[0][0] = l_mover;
    L_M_MAT[0][1] = 0.0f;
    L_M_MAT[1][0] = 0.0f;
    L_M_MAT[1][1] = l_mover;

    R_M_MAT[0][0] = r_mover;
    R_M_MAT[0][1] = 0.0f;
    R_M_MAT[1][0] = 0.0f;
    R_M_MAT[1][1] = r_mover;

    g_dappem_model.k = n_pp * safe_inv(R_airgap);
    g_dappem_model.k_i = safe_inv(g_dappem_model.k);
    g_dappem_model.m_c = c_coupling * sqrtf(fmaxf(l_stator * l_mover, 0.0f));
    g_dappem_model.m_c_i = safe_inv(g_dappem_model.m_c);
    g_dappem_model.k_m_c = g_dappem_model.k * g_dappem_model.m_c;
    g_dappem_model.k_m_c_i = safe_inv(g_dappem_model.k_m_c);
    g_dappem_model.r_s = r_stator;
    g_dappem_model.r_m = r_mover;
    g_dappem_model.l_s = l_stator;
    g_dappem_model.l_m = l_mover;
    g_dappem_model.D = l_stator * l_mover - g_dappem_model.m_c * g_dappem_model.m_c;
    g_dappem_model.D_i = safe_inv(g_dappem_model.D);
    g_dappem_model.a_s = l_mover * g_dappem_model.D_i;
    g_dappem_model.a_m = l_stator * g_dappem_model.D_i;
    g_dappem_model.b = -g_dappem_model.m_c * g_dappem_model.D_i;
    g_dappem_model.f_max = i_amp_s * i_amp_m * g_dappem_model.k_m_c;

    LPM_I_SS_MAT[0][0] = g_dappem_model.a_s;
    LPM_I_SS_MAT[0][1] = 0.0f;
    LPM_I_SS_MAT[1][0] = 0.0f;
    LPM_I_SS_MAT[1][1] = g_dappem_model.a_s;

    LPM_I_MM_MAT[0][0] = g_dappem_model.a_m;
    LPM_I_MM_MAT[0][1] = 0.0f;
    LPM_I_MM_MAT[1][0] = 0.0f;
    LPM_I_MM_MAT[1][1] = g_dappem_model.a_m;

    f_max = g_dappem_model.f_max;

    dapp_mat_update();

    if (myDAPP != NULL) {
        dapp_init(myDAPP, &myDAPP_config);
        dapp_update_mat(myDAPP);
    }
}

void set_PID_controller(void)
{
    PID_config_t pos_cfg = {
        .P = P_pos,
        .I = I_pos,
        .D = 0.0f,
        .n_data = 64,
    };
    PID_config_t vel_cfg = {
        .P = P_vel,
        .I = I_vel,
        .D = 0.0f,
        .n_data = 64,
    };

    if (g_dappem_runtime.pid_pos == NULL) {
        g_dappem_runtime.pid_pos = PID_create_with_config_id(&pos_cfg, (hbridgeString)"pid_pos");
    } else {
        PID_set(g_dappem_runtime.pid_pos, &pos_cfg);
    }

    if (g_dappem_runtime.pid_vel == NULL) {
        g_dappem_runtime.pid_vel = PID_create_with_config_id(&vel_cfg, (hbridgeString)"pid_vel");
    } else {
        PID_set(g_dappem_runtime.pid_vel, &vel_cfg);
    }
}

void set_cmds(void)
{
    dappem_refresh_drive_terms();
}

void set_params(void)
{
    dappem_refresh_drive_terms();
    dappem_recompute_model();
    set_PID_controller();
    dappem_init_hbridges();
}

void dappem_restart(void)
{
    memset(x_VEC, 0, sizeof(x_VEC));
    memset(x_dot_VEC, 0, sizeof(x_dot_VEC));
    memset(I_S_VEC, 0, sizeof(I_S_VEC));
    memset(I_S_dot_VEC, 0, sizeof(I_S_dot_VEC));
    memset(I_S_old_VEC, 0, sizeof(I_S_old_VEC));
    memset(I_S_dot_old_VEC, 0, sizeof(I_S_dot_old_VEC));
    memset(I_M_VEC, 0, sizeof(I_M_VEC));
    memset(I_M_dot_VEC, 0, sizeof(I_M_dot_VEC));
    memset(I_M_old_VEC, 0, sizeof(I_M_old_VEC));
    memset(I_M_dot_old_VEC, 0, sizeof(I_M_dot_old_VEC));
    memset(I_S_ref_VEC, 0, sizeof(I_S_ref_VEC));
    memset(I_S_ref_dot_VEC, 0, sizeof(I_S_ref_dot_VEC));
    memset(I_S_ref_old_VEC, 0, sizeof(I_S_ref_old_VEC));
    memset(I_M_ref_VEC, 0, sizeof(I_M_ref_VEC));
    memset(I_M_ref_dot_VEC, 0, sizeof(I_M_ref_dot_VEC));
    memset(I_M_ref_old_VEC, 0, sizeof(I_M_ref_old_VEC));
    memset(VS_S_VEC, 0, sizeof(VS_S_VEC));
    memset(VS_M_VEC, 0, sizeof(VS_M_VEC));
    memset(VS_S_prev_VEC, 0, sizeof(VS_S_prev_VEC));
    memset(VS_M_prev_VEC, 0, sizeof(VS_M_prev_VEC));
    memset(V_S_VEC, 0, sizeof(V_S_VEC));
    memset(V_M_VEC, 0, sizeof(V_M_VEC));
    memset(Phi_SS_VEC, 0, sizeof(Phi_SS_VEC));
    memset(Phi_MM_VEC, 0, sizeof(Phi_MM_VEC));
    memset(Phi_SM_VEC, 0, sizeof(Phi_SM_VEC));
    memset(Phi_MS_VEC, 0, sizeof(Phi_MS_VEC));
    memset(HB_state, 0, sizeof(HB_state));
    memset(VS_B, 0, sizeof(VS_B));
    memset(&DAPP_DATA, 0, sizeof(DAPP_DATA));
    memset(&DAPP_RESOLVER_DATA, 0, sizeof(DAPP_RESOLVER_DATA));

    DAPP_DATA.n_samples = DAPPEM_DATA_SAMPLES;
    DAPP_RESOLVER_DATA.n_samples = DAPPEM_DATA_SAMPLES;
    hb_buf_wptr = 0;
    k_tics = 0;
    x_hat_s = 0.0f;
    x_hat_s_old = 0.0f;
    x_hat_s_dot = 0.0f;
    x_hat_m = 0.0f;
    x_hat_m_old = 0.0f;
    x_hat_m_dot = 0.0f;
    p_cntl = 0.0f;
    v_cntl = 0.0f;
    p_err = 0.0f;
    v_err = 0.0f;
    am = 0.0f;
    v_ang = 0.0f;
    ang_s = 0.0f;
    ang_m = 0.0f;
    phase_cntl = 0.0f;
    Phase_ = 0.0f;
    f_EM = 0.0f;
    f_EM_ = 0.0f;
}

void dappem_reset(void)
{
    dappem_restart();

    if (g_dappem_runtime.soft_stator != NULL) {
        soft_reset(g_dappem_runtime.soft_stator);
    }
    if (g_dappem_runtime.soft_mover != NULL) {
        soft_reset(g_dappem_runtime.soft_mover);
    }
}

void dappem_state_x(char *buffer)
{
    if (buffer == NULL) {
        return;
    }
    snprintf(buffer, 96, "x=%0.6f xd=%0.6f xh_s=%0.6f xh_m=%0.6f", x_VEC[1], x_VEC[0], x_hat_s, x_hat_m);
}

void dappem_state_i(char *buffer)
{
    if (buffer == NULL) {
        return;
    }
    snprintf(buffer, 128, "Is=[%0.3f,%0.3f] Im=[%0.3f,%0.3f] Isr=[%0.3f,%0.3f] Imr=[%0.3f,%0.3f]",
        I_S_VEC[0], I_S_VEC[1], I_M_VEC[0], I_M_VEC[1],
        I_S_ref_VEC[0], I_S_ref_VEC[1], I_M_ref_VEC[0], I_M_ref_VEC[1]);
}

void init_dappem(void)
{
    if (console_mutex == NULL) {
        console_mutex = xSemaphoreCreateMutex();
    }
    if (data_rdy_sem == NULL) {
        data_rdy_sem = xSemaphoreCreateBinary();
    }

    dappem_restart();
    set_cmds();
    dappem_recompute_model();
    set_PID_controller();

    if (g_dappem_runtime.soft_stator == NULL) {
        g_dappem_runtime.soft_stator = soft_create_with_steps_id(32, (hbridgeString)"soft_s");
    } else {
        soft_reset(g_dappem_runtime.soft_stator);
    }

    if (g_dappem_runtime.soft_mover == NULL) {
        g_dappem_runtime.soft_mover = soft_create_with_steps_id(32, (hbridgeString)"soft_m");
    } else {
        soft_reset(g_dappem_runtime.soft_mover);
    }

    dappem_init_filters();
    dappem_init_hbridges();

    if (myDAPP != NULL) {
        dapp_destroy(myDAPP);
    }
    myDAPP = dapp_create_with_config(&myDAPP_config);

    dappem_recompute_model();
    Matrix_verification();

    INIT = true;
    ESP_LOGI(TAG, "initialized C runtime, k=%f m_c=%f", g_dappem_model.k, g_dappem_model.m_c);
}
