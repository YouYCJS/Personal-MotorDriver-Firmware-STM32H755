#ifndef _DAPGPIO_H
#define _DAPGPIO_H
/* STM32 판: ESP 핀 번호 대신 다리(half-bridge) 번호. 실제 HS/LS 핀은 PWM 층(3단계)이 정한다 */
#include "esp_types.h"
#include "driver/gpio.h"
#include "driver/dedic_gpio.h"

#define STATOR_A_PWML   0
#define STATOR_A_PWMR   1
#define STATOR_B_PWML   2
#define STATOR_B_PWMR   3
#define MOVER_A_PWML    4
#define MOVER_A_PWMR    5
#define MOVER_B_PWML    6
#define MOVER_B_PWMR    7
#define NUM_GPIO_PINS   1
#endif
