#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void set_hb_mw_pwm_stator_a(uint32_t duty_l, uint32_t duty_r);
void set_hb_mw_pwm_stator_b(uint32_t duty_l, uint32_t duty_r);
void set_hb_mw_pwm_mover_a (uint32_t duty_l, uint32_t duty_r);
void set_hb_mw_pwm_mover_b (uint32_t duty_l, uint32_t duty_r);
void set_hb_mw_pwm_all(const uint32_t duty[8]);
#ifdef __cplusplus
}
#endif
