#include "dapp_usb_stream.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "dappem_global.h"
#include "protocol.h"
#include "tusb_serial.h"

#define DAPP_USB_STREAM_ITF 0u
#define DAPP_USB_STREAM_TASK_STACK 12288
#define DAPP_USB_STREAM_TASK_PRIO 4
#define DAPP_USB_RESOLVER_TX_DECIM 4u

static uint8_t s_dapp_tx_seq = 0;
static uint8_t s_adc_tx_seq = 0;
static uint8_t s_resolver_tx_seq = 0;
static uint8_t s_resolver_tx_decim = 0;
static uint8_t s_dapp_frame[PROTO_MAX_FRAME_WIRE] = {0};
static uint8_t s_adc_frame[PROTO_MAX_FRAME_WIRE] = {0};
static uint8_t s_resolver_frame[PROTO_MAX_FRAME_WIRE] = {0};
static PayloadDappStream s_dapp_payload = {0};
static PayloadAdcData s_adc_payload = {0};
static PayloadResolverData s_resolver_payload = {0};
static float s_last_resolver_pos = 0.0f;
static float s_last_resolver_vel = 0.0f;

static float dapp_usb_stream_sanitize_resolver(float value, float fallback)
{
    if (!isfinite(value)) {
        return fallback;
    }

    return value;
}

static uint8_t dapp_usb_stream_get_resolver_tx_decim(void)
{
    if (resolver_i_src == DAPPEM_RESOLVER_I_SRC_MODEL) {
        return 1u;
    }

    return DAPP_USB_RESOLVER_TX_DECIM;
}

static bool dapp_usb_stream_send_ready_half(void)
{
    size_t dapp_frame_len = 0;
    size_t adc_frame_len = 0;
    size_t resolver_frame_len = 0;
    const int base_idx = DAPP_DATA.r_idx;
    dapp_resolver_sample_t resolver_samples[DAPP_STREAM_BATCH] = {0};
    int sample_count = DAPP_DATA.n_samples / 2;
    bool resolver_stored = true;
    int resolver_count = 0;

    if (sample_count > (int)DAPP_STREAM_BATCH) {
        sample_count = (int)DAPP_STREAM_BATCH;
    }

    for (int i = 0; i < sample_count; ++i) {
        const int idx = (base_idx + i) % DAPP_DATA.n_samples;
        const dapp_data_t *sample = &DAPP_DATA.dap_samples[idx];

        s_dapp_payload.samples[i].pos = sample->x[1];
        s_dapp_payload.samples[i].vel = sample->x[0];
        s_dapp_payload.samples[i].i_m0 = sample->I_ref[0];
        s_dapp_payload.samples[i].i_m1 = sample->I_ref[1];
        s_dapp_payload.samples[i].i_s0 = sample->I_ref[2];
        s_dapp_payload.samples[i].i_s1 = sample->I_ref[3];

        s_adc_payload.samples[i].adc_ch0 = sample->V_tld[0];
        s_adc_payload.samples[i].adc_ch1 = sample->V_tld[1];
        s_adc_payload.samples[i].adc_ch2 = sample->V_tld[2];
        s_adc_payload.samples[i].adc_ch3 = sample->V_tld[3];
    }

    if (!proto_build_frame(s_dapp_frame,
                           &dapp_frame_len,
                           MSG_DAPP_STREAM,
                           s_dapp_tx_seq++,
                           s_dapp_payload.samples,
                           (uint16_t)(sample_count * (int)sizeof(PayloadDappSample)))) {
        return false;
    }

    if (!proto_build_frame(s_adc_frame,
                           &adc_frame_len,
                           MSG_ADC_DATA,
                           s_adc_tx_seq++,
                           s_adc_payload.samples,
                           (uint16_t)(sample_count * (int)sizeof(PayloadAdcSample)))) {
        return false;
    }

    if (!tusb_serial_tx_frame_store(DAPP_USB_STREAM_ITF, s_dapp_frame, dapp_frame_len)) {
        return false;
    }

    s_resolver_tx_decim = (uint8_t)((s_resolver_tx_decim + 1u) % dapp_usb_stream_get_resolver_tx_decim());
    if (s_resolver_tx_decim == 0u) {
        resolver_count = dappem_take_resolver_estimate_batch(resolver_samples, (int)DAPP_STREAM_BATCH);
        for (int i = 0; i < resolver_count; ++i) {
            s_resolver_payload.samples[i].pos =
                dapp_usb_stream_sanitize_resolver(resolver_samples[i].pos, s_last_resolver_pos);
            s_resolver_payload.samples[i].vel =
                dapp_usb_stream_sanitize_resolver(resolver_samples[i].vel, s_last_resolver_vel);
            s_last_resolver_pos = s_resolver_payload.samples[i].pos;
            s_last_resolver_vel = s_resolver_payload.samples[i].vel;
        }

        if (resolver_count > 0) {
            if (proto_build_frame(s_resolver_frame,
                                  &resolver_frame_len,
                                  MSG_RESOLVER_DATA,
                                  s_resolver_tx_seq++,
                                  s_resolver_payload.samples,
                                  (uint16_t)(resolver_count * (int)sizeof(PayloadResolverSample)))) {
                resolver_stored = tusb_serial_tx_frame_store(DAPP_USB_STREAM_ITF, s_resolver_frame, resolver_frame_len);
            } else {
                resolver_stored = false;
            }
        }
    }

    if (!tusb_serial_tx_frame_store(DAPP_USB_STREAM_ITF, s_adc_frame, adc_frame_len)) {
        return false;
    }

    return resolver_stored;
}

static void dapp_usb_stream_task(void *p)
{
    (void)p;

    while (data_rdy_sem == NULL) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    while (1) {
        if (xSemaphoreTake(data_rdy_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        (void)dapp_usb_stream_send_ready_half();
    }
}

void vCreate_dapp_usb_stream_task(void *p)
{
    xTaskCreate(dapp_usb_stream_task,
                "dapp_usb_stream",
                DAPP_USB_STREAM_TASK_STACK,
                p,
                DAPP_USB_STREAM_TASK_PRIO,
                NULL);
}
