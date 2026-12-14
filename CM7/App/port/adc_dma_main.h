#pragma once
#ifndef ADC_DMA_H
#define ADC_DMA_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** adc_gpio_pin map  **/
// typedef enum
// {
//     STATOR_A, 
//     STATOR_B, 
//     MOVER_A , 
//     MOVER_B
// } adc_pins;

// need pointer to move adc_dma data  
void vCreate_ADC_DMA_Task(void * p);

/**
 * Copy latest ADC raw values packed in logical order:
 * [MOVER_A, MOVER_B, STATOR_A, STATOR_B].
 */
bool adc_dma_get_latest_packed_ch3456(int16_t out_packed[4]);

/**
 * Copy latest ADC measured currents packed in logical order:
 * [MOVER_A, MOVER_B, STATOR_A, STATOR_B].
 */
bool adc_dma_get_latest_current_packed(float out_packed[4]);

#ifdef __cplusplus
}
#endif

#endif
