#pragma once

#ifndef MW_RECIPROCATION_MODE_H
#define MW_RECIPROCATION_MODE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void reciprocation_mode_init(void);
bool reciprocation_mode_start(float center, float cmd_pos_amplitude, float frequency_hz, int waveform);
void reciprocation_mode_abort(void);
bool reciprocation_mode_is_active(void);
void reciprocation_mode_step(void);

#ifdef __cplusplus
}
#endif

#endif
