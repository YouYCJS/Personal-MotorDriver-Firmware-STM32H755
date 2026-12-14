/*
 * shared/protocol.cpp  –  CRC-16/CCITT, frame builder, state-machine parser.
 *
 * Real-time considerations:
 *   - Zero heap allocation in the parser hot path.
 *   - CRC is computed incrementally as bytes arrive (no second pass).
 *   - Byte-stuffing is handled inline in the state machine.
 */

#include "protocol.h"
#include <string.h>

/* ─────────────────────────────────────────────────────────────────────────── */
/* CRC-16 / CCITT  (poly = 0x1021, init = 0xFFFF, no reflect)                 */
/* ─────────────────────────────────────────────────────────────────────────── */

/* Pre-computed 256-entry lookup table for throughput. */
static const uint16_t CRC16_TABLE[256] = {
    0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
    0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
    0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
    0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
    0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
    0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
    0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
    0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
    0x4884,0x58A5,0x68C6,0x78E7,0x0800,0x1821,0x2842,0x3863,
    0xC98C,0xD9AD,0xE9CE,0xF9EF,0x8908,0x9929,0xA94A,0xB96B,
    0x5AB5,0x4A94,0x7AF7,0x6AD6,0x1A31,0x0A10,0x3A73,0x2A52,
    0xDBBD,0xCB9C,0xFBFF,0xEBDE,0x9B39,0x8B18,0xBB7B,0xAB5A,
    0x6CE6,0x7CC7,0x4CA4,0x5C85,0x2C62,0x3C43,0x0C20,0x1C01,
    0xEDEE,0xFDCF,0xCDAC,0xDD8D,0xAD6A,0xBD4B,0x8D28,0x9D09,
    0x7ED7,0x6EF6,0x5E95,0x4EB4,0x3E53,0x2E72,0x1E11,0x0E30,
    0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
    0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
    0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
    0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
    0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
    0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
    0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
    0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
    0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
    0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
    0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
    0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
    0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
    0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
    0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
    0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
    0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0,
};

static inline uint16_t crc16_update(uint16_t crc, uint8_t byte) {
    return (uint16_t)((crc << 8) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]);
}

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i)
        crc = crc16_update(crc, data[i]);
    return crc;
}

/* ─────────────────────────────────────────────────────────────────────────── */
/* Byte-stuffing helpers                                                       */
/* ─────────────────────────────────────────────────────────────────────────── */

static inline bool needs_stuff(uint8_t b) {
    return b == PROTO_SOF || b == PROTO_EOF || b == PROTO_ESC;
}

/** Write a single byte into buf with stuffing; advance *pos. */
static inline bool stuff_byte(uint8_t *buf, size_t buf_max,
                               size_t *pos, uint8_t b) {
    if (needs_stuff(b)) {
        if (*pos + 2 > buf_max) return false;
        buf[(*pos)++] = PROTO_ESC;
        buf[(*pos)++] = b ^ 0x20u;
    } else {
        if (*pos + 1 > buf_max) return false;
        buf[(*pos)++] = b;
    }
    return true;
}

/* ─────────────────────────────────────────────────────────────────────────── */
/* Frame builder                                                               */
/* ─────────────────────────────────────────────────────────────────────────── */

bool proto_build_frame(uint8_t *out, size_t *out_len,
                       MessageType type, uint8_t seq,
                       const void *payload, uint16_t pay_len) {
    if (pay_len > PROTO_MAX_PAYLOAD) return false;

    const uint8_t *pay = (const uint8_t *)payload;

    /* ── Compute CRC over [type, seq, len_lo, len_hi, payload…] ── */
    uint16_t crc = 0xFFFF;
    crc = crc16_update(crc, (uint8_t)type);
    crc = crc16_update(crc, seq);
    crc = crc16_update(crc, (uint8_t)(pay_len & 0xFF));
    crc = crc16_update(crc, (uint8_t)(pay_len >> 8));
    for (uint16_t i = 0; i < pay_len; ++i)
        crc = crc16_update(crc, pay[i]);

    /* ── Build wire frame with byte stuffing ── */
    size_t pos = 0;
    out[pos++] = PROTO_SOF;   /* SOF – never stuffed */

    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, (uint8_t)type)) return false;
    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, seq))           return false;
    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, (uint8_t)(pay_len & 0xFF))) return false;
    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, (uint8_t)(pay_len >> 8)))   return false;

    for (uint16_t i = 0; i < pay_len; ++i) {
        if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, pay[i])) return false;
    }

    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, (uint8_t)(crc & 0xFF)))  return false;
    if (!stuff_byte(out, PROTO_MAX_FRAME_WIRE, &pos, (uint8_t)(crc >> 8)))    return false;

    out[pos++] = PROTO_EOF;   /* EOF – never stuffed */

    *out_len = pos;
    return true;
}

/* ─────────────────────────────────────────────────────────────────────────── */
/* Frame parser – incremental state machine                                    */
/* ─────────────────────────────────────────────────────────────────────────── */

void frame_parser_init(FrameParser *p) {
    memset(p, 0, sizeof(*p));
    p->state      = PARSE_WAIT_SOF;
    p->crc_accum  = 0xFFFF;
}

static void parser_reset(FrameParser *p) {
    p->state       = PARSE_WAIT_SOF;
    p->pay_len     = 0;
    p->pay_pos     = 0;
    p->esc_pending = false;
    p->crc_accum   = 0xFFFF;
}

int frame_parser_feed(FrameParser *p, uint8_t raw, ParsedFrame *out) {
    /* ── Byte-unstuffing ── apply before state dispatch */
    uint8_t b = raw;

    if (p->state != PARSE_WAIT_SOF && p->state != PARSE_EOF) {
        if (raw == PROTO_SOF) {
            /* Unexpected SOF → 지금 프레임은 버리고, 이 SOF 로 새 프레임 시작
             * (STM32 판 수정 2026-12-11: 원본은 WAIT_SOF 로 돌아가 다음 프레임까지 잃었음) */
            parser_reset(p);
            p->state = PARSE_TYPE;
            return 0;
        }
        if (raw == PROTO_ESC) {
            p->esc_pending = true;
            return 0;
        }
        if (p->esc_pending) {
            b = raw ^ 0x20u;
            p->esc_pending = false;
        }
    }

    switch (p->state) {
    /* ── Wait for start marker ── */
    case PARSE_WAIT_SOF:
        if (raw == PROTO_SOF) {
            parser_reset(p);
            p->state = PARSE_TYPE;
        }
        return 0;

    /* ── Type byte ── */
    case PARSE_TYPE:
        p->type      = b;
        p->crc_accum = crc16_update(p->crc_accum, b);
        p->state     = PARSE_SEQ;
        return 0;

    /* ── Sequence number ── */
    case PARSE_SEQ:
        p->seq       = b;
        p->crc_accum = crc16_update(p->crc_accum, b);
        p->state     = PARSE_LEN_LO;
        return 0;

    /* ── Payload length (little-endian 16-bit) ── */
    case PARSE_LEN_LO:
        p->pay_len   = b;
        p->crc_accum = crc16_update(p->crc_accum, b);
        p->state     = PARSE_LEN_HI;
        return 0;

    case PARSE_LEN_HI:
        p->pay_len  |= ((uint16_t)b << 8);
        p->crc_accum = crc16_update(p->crc_accum, b);
        if (p->pay_len > PROTO_MAX_PAYLOAD) {
            parser_reset(p);
            return -1;
        }
        p->pay_pos = 0;
        p->state   = (p->pay_len > 0) ? PARSE_PAYLOAD : PARSE_CRC_LO;
        return 0;

    /* ── Payload bytes ── */
    case PARSE_PAYLOAD:
        p->payload[p->pay_pos++] = b;
        p->crc_accum = crc16_update(p->crc_accum, b);
        if (p->pay_pos >= p->pay_len)
            p->state = PARSE_CRC_LO;
        return 0;

    /* ── CRC (little-endian) ── */
    case PARSE_CRC_LO:
        p->crc_lo = b;
        p->state  = PARSE_CRC_HI;
        return 0;

    case PARSE_CRC_HI: {
        p->crc_hi = b;
        uint16_t rx_crc = (uint16_t)p->crc_lo | ((uint16_t)p->crc_hi << 8);
        if (rx_crc != p->crc_accum) {
            /* CRC mismatch – discard and resync */
            parser_reset(p);
            return -1;
        }
        p->state = PARSE_EOF;
        return 0;
    }

    /* ── End marker ── */
    case PARSE_EOF:
        if (raw != PROTO_EOF) {
            parser_reset(p);
            return -1;
        }
        /* Frame complete and valid */
        out->type    = (MessageType)p->type;
        out->seq     = p->seq;
        out->pay_len = p->pay_len;
        memcpy(out->payload, p->payload, p->pay_len);
        parser_reset(p);
        return 1;

    default:
        parser_reset(p);
        return 0;
    }
}

/* ─────────────────────────────────────────────────────────────────────────── */
/* Autobaud candidate baud rates (ascending)                                   */
/* Both sides iterate this table; lower rates give slower throughput but more  */
/* robust symbol recovery at the cost of a slightly longer negotiation window. */
/* ─────────────────────────────────────────────────────────────────────────── */

const uint32_t AUTOBAUD_BAUD_RATES[PROTO_AUTOBAUD_NUM_CANDIDATES] = {
    /* Standard UART rates */
    9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600,
    /* High-speed USB: FTDI FT232H, CP2102N, CH343, PL2303HXD, etc. */
    1500000, 2000000, 3000000,  12000000,
};
