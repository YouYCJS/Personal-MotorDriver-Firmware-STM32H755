#pragma once

#ifndef MW_CHARGE_MODE_H
#define MW_CHARGE_MODE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void charge_mode_init(void);
bool charge_mode_start(bool stator_a_enable,
                       float i_amp_a,
                       float freq_a,
                       bool stator_b_enable,
                       float i_amp_b,
                       float freq_b,
                       bool mover_rectify_enable,
                       bool mover_a_enable,
                       bool mover_b_enable);
void charge_mode_abort(void);
bool charge_mode_is_active(void);
void charge_mode_step(void);

#ifdef __cplusplus
}
#endif

#endif
