#pragma once
/*
 * shared/protocol.h  –  Binary USB serial protocol.
 *
 * Frame layout (all multi-byte fields are little-endian):
 *
 *  ┌────────┬──────┬─────┬─────────┬───────────────┬──────────┬────────┐
 *  │ SOF(1) │TY(1) │SEQ(1)│LEN(2) │  PAYLOAD(LEN) │ CRC16(2) │ EOF(1) │
 *  └────────┴──────┴─────┴─────────┴───────────────┴──────────┴────────┘
 *
 *  SOF  = 0xAA   (start-of-frame marker)
 *  EOF  = 0x55   (end-of-frame marker)
 *  TY   = MessageType (1 byte)
 *  SEQ  = sequence counter [0-255], wraps; used for duplicate/drop detection
 *  LEN  = payload length in bytes (uint16_t, max PROTO_MAX_PAYLOAD)
 *  CRC16= CRC-16/CCITT (poly 0x1021, init 0xFFFF) over TY+SEQ+LEN+PAYLOAD
 *
 * Byte stuffing: if SOF(0xAA) or EOF(0x55) or ESC(0xBB) appear inside the
 * payload, they are escaped as:  ESC  (byte ^ 0x20).
 * Stuffing/unstuffing happens on TY..CRC16 (everything between SOF and EOF).
 *
 * Real-time performance notes:
 *  - Fixed overhead: 7 bytes (SOF+TY+SEQ+LEN+CRC+EOF) plus stuffing overhead.
 *  - Smallest command frames (e.g. CMD_REQUEST_SNAPSHOT) have 0-byte payload →
 *    minimum wire size = 7 bytes ≈ 58 µs at 115 200 baud.
 *  - The parser is a non-allocating state machine suitable for ISR context.
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ─────────────────────────────────────────────────────────────────────────── */
/* Protocol constants                                                          */
/* ─────────────────────────────────────────────────────────────────────────── */

#define PROTO_SOF             0xAAu
#define PROTO_EOF             0x55u
#define PROTO_ESC             0xBBu
#define PROTO_BAUD           4000000
#define PROTO_MAX_PAYLOAD     1024u
#define PROTO_MAX_FRAME_RAW   (7u + PROTO_MAX_PAYLOAD)
/* Worst case after stuffing: every byte needs escaping */
#define PROTO_MAX_FRAME_WIRE  (7u + PROTO_MAX_PAYLOAD * 2u)

#define PROTO_HEADER_SIZE     5u   /* TY + SEQ + LEN(2) – inside frame, post-SOF */
#define PROTO_CRC_SIZE        2u
#define PROTO_OVERHEAD        (1u + PROTO_HEADER_SIZE + PROTO_CRC_SIZE + 1u) /* SOF+hdr+crc+EOF */

#define PROTO_RETRANSMIT_MAX  3u
#define PROTO_ACK_TIMEOUT_MS  50u    /* 50 ms max round-trip (USB FS latency ~1ms) */
#define PROTO_HEARTBEAT_MS    2000u  /* heartbeat every 2 s */

/* ─────────────────────────────────────────────────────────────────────────── */
/* Message types                                                               */
/* ─────────────────────────────────────────────────────────────────────────── */

typedef enum __attribute__((packed)) {
    /* Protocol-level */
    MSG_ACK                   = 0x01,
    MSG_NAK                   = 0x02,
    MSG_HEARTBEAT             = 0x03,
    MSG_BAUD_PROBE            = 0x04,   /* UI→Controller: autobaud negotiation probe */
    MSG_BAUD_ACK              = 0x05,   /* Controller→UI: autobaud confirmation      */

    /* UI → Controller commands */
    MSG_CMD_LOGIN             = 0x10,
    MSG_CMD_LOGOUT            = 0x11,
    MSG_CMD_SET_MODE          = 0x12,
    MSG_CMD_SET_TEMPERATURE   = 0x13,
    MSG_CMD_SET_ZONE_CONFIG   = 0x14,
    MSG_CMD_SET_SCHEDULE      = 0x15,
    MSG_CMD_DEL_SCHEDULE      = 0x16,
    MSG_CMD_ACK_ALERT         = 0x17,
    MSG_CMD_REQUEST_SNAPSHOT  = 0x18,
    MSG_CMD_RUN_DIAGNOSTICS   = 0x19,
    MSG_CMD_GET_HISTORY       = 0x1A,

    /* Controller → UI events */
    MSG_EVT_SNAPSHOT          = 0x30,
    MSG_EVT_ALERT             = 0x31,
    MSG_EVT_SENSOR_UPDATE     = 0x32,
    MSG_EVT_MODE_CHANGED      = 0x33,
    MSG_EVT_DIAG_REPORT       = 0x34,
    MSG_EVT_HISTORY_DATA      = 0x35,
    MSG_EVT_FIRMWARE_STATUS   = 0x36,

    /* adc_data */
    MSG_ADC_DATA               = 0x40,
    MSG_HB_DATA                = 0x41,
    MSG_DAPP_STREAM            = 0x42,
    MSG_RESOLVER_DATA          = 0x43,
    MSG_TEMP_DATA              = 0x44,

    /* STM32 판: 콘솔 명령 · 응답을 같은 포트(가상 COM 하나)로 */
    MSG_CONSOLE_CMD            = 0x50,  /* PC -> 보드, UTF-8 명령 한 줄 */
    MSG_CONSOLE_TEXT           = 0x51,  /* 보드 -> PC, UTF-8 출력 글자 */

} MessageType;

/* ─────────────────────────────────────────────────────────────────────────── */
/* Packed payload structs                                                      */
/* ─────────────────────────────────────────────────────────────────────────── */

/* MSG_ACK */
typedef struct __attribute__((packed)) {
    uint8_t ref_seq;    /* SEQ of the acknowledged message */
    uint8_t success;    /* 1 = ok */
    uint8_t data[128];  /* optional: e.g. session token on login ACK */
    uint8_t data_len;
} PayloadAck;

/* MSG_NAK */
typedef struct __attribute__((packed)) {
    uint8_t ref_seq;
    uint8_t error_code; /* ProtoError enum */
    char    message[48];
} PayloadNak;

/* MSG_HEARTBEAT */
typedef struct __attribute__((packed)) {
    int64_t timestamp_ms;
    uint32_t uptime_s;
} PayloadHeartbeat;

/* MSG_BAUD_PROBE / MSG_BAUD_ACK ── autobaud negotiation (exchanged before login)
 *
 * The UI device (initiator) sends MSG_BAUD_PROBE at each candidate baud rate.
 * The controller (listener) scans candidate baud rates; on receiving a valid
 * probe it sends MSG_BAUD_ACK and both sides lock to the negotiated rate.
 */
#define PROTO_AUTOBAUD_MAGIC           "ABR!"
#define PROTO_AUTOBAUD_NUM_CANDIDATES   12
#define PROTO_AUTOBAUD_TIMEOUT_S        10  /* per-side scan timeout (s) */

typedef struct __attribute__((packed)) {
    uint32_t baud;      /* symbol rate the probe was transmitted at */
    uint8_t  magic[4];  /* must equal PROTO_AUTOBAUD_MAGIC          */
} PayloadBaudProbe;

typedef struct __attribute__((packed)) {
    uint32_t confirmed_baud;  /* echo of probe baud; both sides lock to this */
} PayloadBaudAck;

/** Candidate baud rates tried during autobaud, ascending order.
 *  Defined once in protocol.cpp. */
extern const uint32_t AUTOBAUD_BAUD_RATES[PROTO_AUTOBAUD_NUM_CANDIDATES];

/* MSG_CMD_LOGIN */
typedef struct __attribute__((packed)) {
    char username[USERNAME_LEN];
    char password[64];
} PayloadLogin;

/* MSG_CMD_SET_MODE */
typedef struct __attribute__((packed)) {
    char     zone_id[ZONE_ID_LEN];
    HVACMode mode;
    uint8_t  _pad[3];
} PayloadSetMode;

/* MSG_CMD_SET_TEMPERATURE */
typedef struct __attribute__((packed)) {
    char    zone_id[ZONE_ID_LEN];
    float   setpoint;
} PayloadSetTemp;

/* MSG_CMD_SET_ZONE_CONFIG */
typedef struct __attribute__((packed)) {
    ZoneConfig config;
} PayloadSetZoneConfig;

/* MSG_CMD_SET_SCHEDULE */
typedef struct __attribute__((packed)) {
    ScheduleEntry entry;
} PayloadSetSchedule;

/* MSG_CMD_DEL_SCHEDULE */
typedef struct __attribute__((packed)) {
    char schedule_id[SCHEDULE_ID_LEN];
} PayloadDelSchedule;

/* MSG_CMD_ACK_ALERT */
typedef struct __attribute__((packed)) {
    char alert_id[ALERT_ID_LEN];
} PayloadAckAlert;

/* MSG_CMD_GET_HISTORY */
typedef struct __attribute__((packed)) {
    char    zone_id[ZONE_ID_LEN];
    int64_t from_ms;
    int64_t to_ms;
} PayloadGetHistory;

/* MSG_EVT_SENSOR_UPDATE */
typedef struct __attribute__((packed)) {
    char    zone_id[ZONE_ID_LEN];
    float   temperature;
    float   humidity;
    int64_t timestamp_ms;
} PayloadSensorUpdate;

/* MSG_EVT_MODE_CHANGED */
typedef struct __attribute__((packed)) {
    char     zone_id[ZONE_ID_LEN];
    HVACMode old_mode;
    HVACMode new_mode;
    uint8_t  _pad[2];
} PayloadModeChanged;

#define DAPP_STREAM_BATCH 16u

/* MSG_ADC_DATA */
typedef struct __attribute__((packed)) {
    float adc_ch0;
    float adc_ch1;
    float adc_ch2;
    float adc_ch3;
} PayloadAdcSample;

typedef struct __attribute__((packed)) {
    PayloadAdcSample samples[DAPP_STREAM_BATCH];
} PayloadAdcData;

/* MSG_HB_DATA */
typedef struct __attribute__((packed)) {
    float vs_m0;
    float vs_m1;
    float vs_s0;
    float vs_s1;
} PayloadHbSample;

typedef struct __attribute__((packed)) {
    PayloadHbSample samples[DAPP_STREAM_BATCH];
} PayloadHbData;

/* MSG_DAPP_STREAM */
typedef struct __attribute__((packed)) {
    float pos;
    float vel;
    float i_m0;
    float i_m1;
    float i_s0;
    float i_s1;
} PayloadDappSample;

typedef struct __attribute__((packed)) {
    PayloadDappSample samples[DAPP_STREAM_BATCH];
} PayloadDappStream;

/* MSG_RESOLVER_DATA */
typedef struct __attribute__((packed)) {
    float pos;
    float vel;
} PayloadResolverSample;

typedef struct __attribute__((packed)) {
    PayloadResolverSample samples[DAPP_STREAM_BATCH];
} PayloadResolverData;

/* MSG_TEMP_DATA */
typedef struct __attribute__((packed)) {
    float temperature_c;
} PayloadTempData;

/* MSG_EVT_HEARTBEAT_DATA */
typedef struct __attribute__((packed)) {
    int64_t timestamp_ms;
    uint32_t uptime_s;
} PayloadHeartbeatData;

/* MSG_EVT_SNAPSHOT – snapshot is large; sent inline */
typedef SystemSnapshot PayloadSnapshot;

/* MSG_EVT_ALERT */
typedef SystemAlert PayloadAlert;

/* MSG_EVT_DIAG_REPORT */
typedef DiagReport PayloadDiagReport;

/* MSG_EVT_HISTORY_DATA (variable-length: count + array) */
#define HIST_MAX_POINTS  64
typedef struct __attribute__((packed)) {
    char         zone_id[ZONE_ID_LEN];
    uint16_t     count;
    HistDataPoint points[HIST_MAX_POINTS];
} PayloadHistoryData;

/* ─────────────────────────────────────────────────────────────────────────── */
/* Error codes (used in NAK)                                                   */
/* ─────────────────────────────────────────────────────────────────────────── */

typedef enum __attribute__((packed)) {
    PROTO_ERR_OK             = 0x00,
    PROTO_ERR_AUTH_REQUIRED  = 0x10,
    PROTO_ERR_AUTH_INVALID   = 0x11,
    PROTO_ERR_AUTH_FAILED    = 0x12,
    PROTO_ERR_UNKNOWN_TYPE   = 0x20,
    PROTO_ERR_BAD_PAYLOAD    = 0x21,
    PROTO_ERR_ZONE_NOT_FOUND = 0x30,
    PROTO_ERR_SETPOINT_RANGE = 0x31,
    PROTO_ERR_INVALID_CRON   = 0x32,
    PROTO_ERR_ALERT_MISSING  = 0x33,
    PROTO_ERR_INTERNAL       = 0xFF,
} ProtoError;

/* ─────────────────────────────────────────────────────────────────────────── */
/* Frame builder / parser                                                      */
/* ─────────────────────────────────────────────────────────────────────────── */

/** Compute CRC-16/CCITT (poly=0x1021, init=0xFFFF) over data[0..len-1]. */
uint16_t crc16_ccitt(const uint8_t *data, size_t len);

/**
 * Build a wire frame.
 *
 * @param out       Output buffer (must be >= PROTO_MAX_FRAME_WIRE bytes)
 * @param out_len   [out] Number of bytes written to out
 * @param type      Message type
 * @param seq       Sequence number
 * @param payload   Pointer to payload bytes (may be NULL if pay_len == 0)
 * @param pay_len   Payload length in bytes
 * @return true on success, false if payload exceeds PROTO_MAX_PAYLOAD
 */
bool proto_build_frame(uint8_t *out, size_t *out_len,
                       MessageType type, uint8_t seq,
                       const void *payload, uint16_t pay_len);

/* ─────────────────────────────────────────────────────────────────────────── */
/* Non-allocating incremental frame parser (state machine)                     */
/* ─────────────────────────────────────────────────────────────────────────── */

typedef enum {
    PARSE_WAIT_SOF,
    PARSE_TYPE,
    PARSE_SEQ,
    PARSE_LEN_LO,
    PARSE_LEN_HI,
    PARSE_PAYLOAD,
    PARSE_CRC_LO,
    PARSE_CRC_HI,
    PARSE_EOF,
} ParseState;

typedef struct {
    ParseState state;
    uint8_t    type;
    uint8_t    seq;
    uint16_t   pay_len;
    uint16_t   pay_pos;
    uint8_t    payload[PROTO_MAX_PAYLOAD];
    uint8_t    crc_lo;
    uint8_t    crc_hi;
    bool       esc_pending;   /* byte-stuffing: next byte needs XOR 0x20 */
    /* CRC running accumulator (covers type+seq+len+payload) */
    uint16_t   crc_accum;
} FrameParser;

/** Complete frame, delivered to the application. */
typedef struct {
    MessageType type;
    uint8_t     seq;
    uint16_t    pay_len;
    uint8_t     payload[PROTO_MAX_PAYLOAD];
} ParsedFrame;

/** Initialise (or reset) a parser instance. */
void frame_parser_init(FrameParser *p);

/**
 * Feed a single raw byte into the parser.
 *
 * @param p      Parser state
 * @param byte   Incoming byte
 * @param out    Filled when a complete, CRC-valid frame is received
 * @return  1  frame complete (out is valid)
 *          0  frame in progress
 *         -1  frame error (bad CRC, bad EOF, oversize payload) – parser reset
 */
int frame_parser_feed(FrameParser *p, uint8_t byte, ParsedFrame *out);

#ifdef __cplusplus
} /* extern "C" */
#endif
