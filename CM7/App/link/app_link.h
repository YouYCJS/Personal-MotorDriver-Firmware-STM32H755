#pragma once
/* app_link — PC 와의 한 포트 통신 (STM32 판, 2026-12-11)
 *
 * 원본 ESP32 는 스트림(TinyUSB) + 콘솔(UART) 두 포트였다. NUCLEO 는 ST-LINK 가상 COM 하나라
 * 콘솔 명령 · 응답도 프레임에 실어 같은 포트로 보낸다.
 *   PC -> 보드 : MSG_CONSOLE_CMD (0x50)  UTF-8 명령 한 줄, 예 "dap_set P_pos 1.5"
 *   보드 -> PC : MSG_CONSOLE_TEXT (0x51) 명령 출력 글자
 *               MSG_DAPP_STREAM · MSG_ADC_DATA · MSG_RESOLVER_DATA · MSG_TEMP_DATA (원본과 같음)
 * PC 쪽 짝: UI_python_stm32 (가짜 보드 모드로 보드 없이 시험 가능)
 *
 * 하드웨어(USART3 + DMA) 연결은 6단계: app_link_port_write() 를 구현하고, 수신 바이트를
 * app_link_rx_bytes() 로 넣어 주면 된다. 지금은 약한(weak) 빈 구현이라 아무것도 안 나감.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int (*app_cmd_fn)(int argc, char **argv);

#define APP_LINK_MAX_CMDS   32
#define APP_LINK_MAX_ARGS   64   /* UI 의 dap_set 한 줄은 이름·값 20쌍 넘게 옴 (원본 ESP 콘솔은 16개 한도라 잘렸을 수 있음) */
#define APP_LINK_CMD_QUEUE  4

void app_link_init(void);

/* 명령 등록 (원본 esp_console_cmd_register 대신). 이름 · 함수 · 한 줄 설명 */
bool app_link_register(const char *name, app_cmd_fn fn, const char *help);

/* 수신: UART 인터럽트/DMA 에서 불러도 됨 (프레임이 다 오면 명령을 줄에 넣기만 함) */
void app_link_rx_bytes(const uint8_t *data, size_t len);

/* 줄에 쌓인 명령 실행 — 작업(task)에서 주기적으로 부름 */
void app_link_poll(void);

/* 보내기 */
bool app_link_send(MessageType type, const void *payload, uint16_t len);
int  app_link_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* 하드웨어 층 (6단계에서 USART3 DMA 로 구현). 성공하면 true */
bool app_link_port_write(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
