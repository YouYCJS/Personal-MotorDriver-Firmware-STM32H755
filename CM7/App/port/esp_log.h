#pragma once
#include <stdio.h>
#ifndef APP_LOG_LEVEL
#define APP_LOG_LEVEL 3   /* 0 없음, 1 E, 2 W, 3 I, 4 D, 5 V */
#endif
#define APP_LOG_(lvl, ch, tag, fmt, ...) do { if (APP_LOG_LEVEL >= (lvl)) printf(ch " (%s) " fmt "\r\n", (tag), ##__VA_ARGS__); } while (0)
#define ESP_LOGE(tag, fmt, ...) APP_LOG_(1, "E", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) APP_LOG_(2, "W", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) APP_LOG_(3, "I", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) APP_LOG_(4, "D", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGV(tag, fmt, ...) APP_LOG_(5, "V", tag, fmt, ##__VA_ARGS__)
