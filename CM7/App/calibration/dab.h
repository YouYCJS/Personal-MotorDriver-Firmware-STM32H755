#pragma once

#ifndef MW_DAB_MODE_H
#define MW_DAB_MODE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void dab_mode_init(void);
bool dab_mode_start(bool stator_a_enable,
                    bool stator_b_enable,
                    bool mover_a_enable,
                    bool mover_b_enable,
                    float amp_stator,
                    float amp_mover,
                    float freq_hz,
                    float phase_deg);
void dab_mode_abort(void);
bool dab_mode_is_active(void);
void dab_mode_step(void);

#ifdef __cplusplus
}
#endif

#endif

