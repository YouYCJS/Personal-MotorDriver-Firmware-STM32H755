#pragma once
/* ESP-IDF 전용 FreeRTOS 확장을 표준 FreeRTOS 로.
 * ESP 는 portENTER_CRITICAL(&mux) (인자 1개), 표준은 portENTER_CRITICAL() (인자 없음).
 * 둘 다 받도록 가변 인자 매크로로 다시 정의 — M7 단일 코어라 spinlock 없이 임계 구역이면 같다 */
#include <FreeRTOS.h>
#include <task.h>
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#undef portENTER_CRITICAL
#undef portEXIT_CRITICAL
#define portENTER_CRITICAL(...)      vPortEnterCritical()
#define portEXIT_CRITICAL(...)       vPortExitCritical()
