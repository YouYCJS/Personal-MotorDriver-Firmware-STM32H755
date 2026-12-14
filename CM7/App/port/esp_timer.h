#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* 부팅 뒤 µs. DWT 사이클 카운터 사용 (port_stubs.c) */
int64_t esp_timer_get_time(void);
#ifdef __cplusplus
}
#endif
