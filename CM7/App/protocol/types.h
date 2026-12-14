#pragma once
/*
 * shared/types.h  –  HVAC system data types (C POD structs for cross-language
 *                    compatibility and cache-friendly layout).
 */

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Enumerations ─────────────────────────────────────────────────────────── */

typedef enum __attribute__((packed)) {
    HVAC_MODE_OFF        = 0,
    HVAC_MODE_COOLING    = 1,
    HVAC_MODE_HEATING    = 2,
    HVAC_MODE_FAN        = 3,
    HVAC_MODE_AUTO       = 4,
    HVAC_MODE_ECO        = 5,
    HVAC_MODE_DEHUMIDIFY = 6,
} HVACMode;

typedef enum __attribute__((packed)) {
    ALERT_INFO     = 0,
    ALERT_WARNING  = 1,
    ALERT_ERROR    = 2,
    ALERT_CRITICAL = 3,
} AlertSeverity;

typedef enum __attribute__((packed)) {
    SYS_STATUS_OK       = 0,
    SYS_STATUS_DEGRADED = 1,
    SYS_STATUS_FAULT    = 2,
} SystemStatus;

/* ── Zone ─────────────────────────────────────────────────────────────────── */

#define ZONE_ID_LEN   16
#define ZONE_NAME_LEN 32
#define MAX_ZONES     8

typedef struct {
    char     id[ZONE_ID_LEN];
    char     name[ZONE_NAME_LEN];
    HVACMode mode;
    float    setpoint_temp;   /* °C */
    float    min_temp;
    float    max_temp;
    bool     enabled;
    uint8_t  _pad[3];
} ZoneConfig;

typedef struct {
    ZoneConfig config;
    float      current_temp;     /* NaN if unknown */
    float      current_humidity; /* NaN if unknown */
    bool       active;
    SystemStatus status;
    uint8_t    _pad[2];
} ZoneState;

/* ── Sensor ───────────────────────────────────────────────────────────────── */

typedef struct {
    char    zone_id[ZONE_ID_LEN];
    float   temperature;
    float   humidity;
    int64_t timestamp_ms;  /* CLOCK_MONOTONIC milliseconds */
    bool    valid;
    uint8_t _pad[3];
} SensorReading;

#define SENSOR_FAULT_CODE_LEN 32

typedef struct {
    char    zone_id[ZONE_ID_LEN];
    char    fault_code[SENSOR_FAULT_CODE_LEN];
    int64_t last_reading_at; /* 0 if never read */
    bool    connected;
    uint8_t _pad[3];
} SensorStatus;

/* ── Alert ────────────────────────────────────────────────────────────────── */

#define ALERT_CODE_LEN    24
#define ALERT_MSG_LEN     96
#define ALERT_ID_LEN      16

typedef struct {
    char         id[ALERT_ID_LEN];
    int64_t      timestamp_ms;
    AlertSeverity severity;
    char         zone_id[ZONE_ID_LEN];
    char         code[ALERT_CODE_LEN];
    char         message[ALERT_MSG_LEN];
    bool         acknowledged;
    uint8_t      _pad[2];
} SystemAlert;

/* ── Schedule ─────────────────────────────────────────────────────────────── */

#define SCHEDULE_ID_LEN    16
#define SCHEDULE_CRON_LEN  32
#define SCHEDULE_LABEL_LEN 48

typedef struct {
    char     id[SCHEDULE_ID_LEN];
    char     zone_id[ZONE_ID_LEN];
    char     cron_expr[SCHEDULE_CRON_LEN];
    char     label[SCHEDULE_LABEL_LEN];
    HVACMode mode;
    float    setpoint_temp;
    bool     enabled;
    uint8_t  _pad[2];
} ScheduleEntry;

/* ── System snapshot ──────────────────────────────────────────────────────── */

#define MAX_ACTIVE_ALERTS 16

typedef struct {
    int64_t      timestamp_ms;
    ZoneState    zones[MAX_ZONES];
    uint8_t      zone_count;
    SystemAlert  active_alerts[MAX_ACTIVE_ALERTS];
    uint8_t      alert_count;
    SystemStatus system_status;
    uint8_t      _pad[1];
} SystemSnapshot;

/* ── Diagnostic ───────────────────────────────────────────────────────────── */

#define DIAG_TEST_NAME_LEN 48
#define DIAG_MSG_LEN       128
#define MAX_DIAG_RESULTS   16

typedef struct {
    char    test_name[DIAG_TEST_NAME_LEN];
    char    message[DIAG_MSG_LEN];
    int64_t timestamp_ms;
    bool    passed;
    uint8_t _pad[3];
} DiagResult;

typedef struct {
    int64_t    run_at_ms;
    DiagResult results[MAX_DIAG_RESULTS];
    uint8_t    result_count;
    bool       overall_passed;
    uint8_t    _pad[2];
} DiagReport;

/* ── History ──────────────────────────────────────────────────────────────── */

typedef struct {
    char     zone_id[ZONE_ID_LEN];
    int64_t  timestamp_ms;
    float    temperature;
    float    humidity;
    float    setpoint;
    HVACMode mode;
    uint8_t  _pad[3];
} HistDataPoint;

/* ── Auth ─────────────────────────────────────────────────────────────────── */

#define TOKEN_LEN    256
#define USERNAME_LEN 32

typedef enum __attribute__((packed)) {
    ROLE_VIEWER   = 0,
    ROLE_OPERATOR = 1,
    ROLE_ADMIN    = 2,
} UserRole;

typedef struct {
    char     username[USERNAME_LEN];
    UserRole role;
    int64_t  expiry_ms;   /* CLOCK_REALTIME */
    uint8_t  _pad[3];
} AuthUser;

/* ── Utility ──────────────────────────────────────────────────────────────── */

static inline int64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000LL;
}

static inline int64_t realtime_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (int64_t)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000LL;
}

#ifdef __cplusplus
} /* extern "C" */
#endif
