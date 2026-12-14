#pragma once

#ifndef MW_RESISTANCE_CAL_H
#define MW_RESISTANCE_CAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RES_COIL_STATOR_A = 0,
    RES_COIL_STATOR_B = 1,
    RES_COIL_MOVER_A  = 2,
    RES_COIL_MOVER_B  = 3,
    RES_COIL_COUNT
} resistance_coil_t;

typedef struct {
    bool valid;
    float i_pos_avg;
    float i_neg_avg;
    float r_pos;
    float r_neg;
    float r_est;
} resistance_result_t;

void resistance_calibration_init(void);
bool resistance_calibration_start_all(void);
void resistance_calibration_abort(void);
bool resistance_calibration_is_active(void);
void resistance_calibration_step(void);
bool resistance_calibration_get_result(resistance_coil_t coil, resistance_result_t *out_result);
const char *resistance_calibration_coil_name(resistance_coil_t coil);

void register_calibration(void);

#ifdef __cplusplus
}
#endif

#endif
