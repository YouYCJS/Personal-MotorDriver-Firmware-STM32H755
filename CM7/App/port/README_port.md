# port — ESP-IDF 대체 헤더 (STM32 이식용, 2026-12-11)
기존 ESP32 코드(Desktop\CODE\2026.06.24)를 고치지 않고 그대로 빌드하려고 ESP-IDF 이름을 STM32 쪽으로 이어 주는 얇은 층.
- esp_log.h : ESP_LOGx → printf (APP_LOG_LEVEL 로 조절). printf 출력은 1단계에서 가상 COM 으로 연결
- esp_err.h : esp_err_t, ESP_OK, ESP_ERROR_CHECK
- esp_timer.h : esp_timer_get_time() → DWT 사이클 카운터(µs)
- freertos/*.h : ESP 식 경로 → STM32 FreeRTOS 헤더
- driver/gpio.h, driver/dedic_gpio.h, esp_types.h : 타입만
- dap_gpio.h : 핀 번호 대신 PWM 다리 번호(0~7). 실제 핀은 3단계 PWM 층이 정함
- adc_dma_main.h, ledc_pwm_main.h : 선언만. 구현은 3 · 4단계에서 (지금은 port_stubs.c 의 빈 함수)
