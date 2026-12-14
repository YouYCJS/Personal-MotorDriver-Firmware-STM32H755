/* 아직 STM32 로 안 옮긴 하드웨어 함수들의 임시 자리 (0단계).
 * PWM: 3단계, ADC: 4단계에서 진짜로 바꾼다. 지금은 아무것도 출력하지 않는다(안전). */
#include <stdio.h>
#include <string.h>
#include "stm32h7xx_hal.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "adc_dma_main.h"
#include "ledc_pwm_main.h"

void app_fatal_error(const char *file, int line, esp_err_t err)
{
    printf("FATAL %s:%d err=%d\r\n", file, line, err);
    __disable_irq();
    while (1) { }
}

int64_t esp_timer_get_time(void)
{
    static uint32_t last = 0;
    static uint64_t acc = 0;
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    uint32_t now = DWT->CYCCNT;
    acc += (uint32_t)(now - last);   /* 400MHz 에서 10.7초마다 넘침 → 자주 부르면 문제없음 */
    last = now;
    return (int64_t)(acc / (SystemCoreClock / 1000000U));
}

/* ---- PWM (3단계에서 HRTIM · TIM1 · TIM8 로) ---- */
void set_hb_mw_pwm_stator_a(uint32_t duty_l, uint32_t duty_r) { (void)duty_l; (void)duty_r; }
void set_hb_mw_pwm_stator_b(uint32_t duty_l, uint32_t duty_r) { (void)duty_l; (void)duty_r; }
void set_hb_mw_pwm_mover_a (uint32_t duty_l, uint32_t duty_r) { (void)duty_l; (void)duty_r; }
void set_hb_mw_pwm_mover_b (uint32_t duty_l, uint32_t duty_r) { (void)duty_l; (void)duty_r; }
void set_hb_mw_pwm_all(const uint32_t duty[8]) { (void)duty; }

/* ---- ADC (4단계에서 ADC1~3 + DMA 로) ---- */
void vCreate_ADC_DMA_Task(void *p) { (void)p; }
bool adc_dma_get_latest_packed_ch3456(int16_t out_packed[4]) { memset(out_packed, 0, 4 * sizeof(int16_t)); return false; }
bool adc_dma_get_latest_current_packed(float out_packed[4]) { memset(out_packed, 0, 4 * sizeof(float)); return false; }

/* protocol/types.h 의 monotonic_ms · realtime_ms 용 (realtime 은 시계가 없어 부팅 뒤 시간과 같음) */
#include <time.h>
int clock_gettime(clockid_t clock_id, struct timespec *tp)
{
    (void)clock_id;
    int64_t us = esp_timer_get_time();
    tp->tv_sec  = (time_t)(us / 1000000LL);
    tp->tv_nsec = (long)((us % 1000000LL) * 1000LL);
    return 0;
}
