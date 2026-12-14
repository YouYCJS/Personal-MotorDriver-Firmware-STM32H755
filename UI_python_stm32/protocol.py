"""Python implementation of the on-device protocol (ESP32 원본 + STM32 판 콘솔 프레임 추가).

Frame layout:
    SOF(1) TYPE(1) SEQ(1) LEN(2) PAYLOAD(LEN) CRC16(2) EOF(1)

Bytes inside TYPE..CRC16 are stuffed when they match SOF/EOF/ESC.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional


PROTO_SOF = 0xAA
PROTO_EOF = 0x55
PROTO_ESC = 0xBB
PROTO_BAUD = 4_000_000
PROTO_MAX_PAYLOAD = 1024
PROTO_MAX_FRAME_WIRE = 7 + (PROTO_MAX_PAYLOAD * 2)
ACK_DATA_MAX = 128
NAK_MESSAGE_LEN = 48


class MessageType(IntEnum):
    MSG_ACK = 0x01
    MSG_NAK = 0x02
    MSG_HEARTBEAT = 0x03
    MSG_BAUD_PROBE = 0x04
    MSG_BAUD_ACK = 0x05

    MSG_CMD_LOGIN = 0x10
    MSG_CMD_LOGOUT = 0x11
    MSG_CMD_SET_MODE = 0x12
    MSG_CMD_SET_TEMPERATURE = 0x13
    MSG_CMD_SET_ZONE_CONFIG = 0x14
    MSG_CMD_SET_SCHEDULE = 0x15
    MSG_CMD_DEL_SCHEDULE = 0x16
    MSG_CMD_ACK_ALERT = 0x17
    MSG_CMD_REQUEST_SNAPSHOT = 0x18
    MSG_CMD_RUN_DIAGNOSTICS = 0x19
    MSG_CMD_GET_HISTORY = 0x1A

    MSG_EVT_SNAPSHOT = 0x30
    MSG_EVT_ALERT = 0x31
    MSG_EVT_SENSOR_UPDATE = 0x32
    MSG_EVT_MODE_CHANGED = 0x33
    MSG_EVT_DIAG_REPORT = 0x34
    MSG_EVT_HISTORY_DATA = 0x35
    MSG_EVT_FIRMWARE_STATUS = 0x36

    MSG_ADC_DATA = 0x40
    MSG_HB_DATA = 0x41
    MSG_DAPP_STREAM = 0x42
    MSG_RESOLVER_DATA = 0x43
    MSG_TEMP_DATA = 0x44

    # STM32 판: 콘솔 명령 · 응답도 같은 포트(가상 COM 하나)로 프레임에 실어 보냄
    MSG_CONSOLE_CMD = 0x50   # PC -> 보드, payload = UTF-8 명령 한 줄 (끝의 CR 없음)
    MSG_CONSOLE_TEXT = 0x51  # 보드 -> PC, payload = UTF-8 출력 글자 (줄바꿈 포함 가능)


@dataclass
class ParsedFrame:
    msg_type: int
    seq: int
    payload: bytes


@dataclass
class AckPayload:
    ref_seq: int
    success: int
    data: bytes
    data_len: int


@dataclass
class NakPayload:
    ref_seq: int
    error_code: int
    message: str


_CRC16_TABLE = (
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
)


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) ^ _CRC16_TABLE[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


def _stuff_byte(out: bytearray, b: int) -> None:
    if b in (PROTO_SOF, PROTO_EOF, PROTO_ESC):
        out.append(PROTO_ESC)
        out.append((b ^ 0x20) & 0xFF)
    else:
        out.append(b & 0xFF)


def build_frame(msg_type: int, seq: int, payload: bytes) -> bytes:
    if payload is None:
        payload = b""
    if len(payload) > PROTO_MAX_PAYLOAD:
        raise ValueError("payload too large")

    core = bytearray()
    core.append(msg_type & 0xFF)
    core.append(seq & 0xFF)
    core.append(len(payload) & 0xFF)
    core.append((len(payload) >> 8) & 0xFF)
    core.extend(payload)

    crc = crc16_ccitt(bytes(core))
    core.append(crc & 0xFF)
    core.append((crc >> 8) & 0xFF)

    frame = bytearray([PROTO_SOF])
    for b in core:
        _stuff_byte(frame, b)
    frame.append(PROTO_EOF)

    if len(frame) > PROTO_MAX_FRAME_WIRE:
        raise ValueError("frame too large")

    return bytes(frame)


def build_ack_payload(ref_seq: int, success: int = 1, data: bytes = b"") -> bytes:
    data = (data or b"")[:ACK_DATA_MAX]
    padded_data = data + (b"\x00" * (ACK_DATA_MAX - len(data)))
    return bytes([(ref_seq & 0xFF), (success & 0xFF)]) + padded_data + bytes([len(data) & 0xFF])


def build_nak_payload(ref_seq: int, error_code: int = 0x21, message: str = "BAD_PAYLOAD") -> bytes:
    raw_msg = message.encode("utf-8", errors="ignore")[: (NAK_MESSAGE_LEN - 1)]
    padded_msg = raw_msg + (b"\x00" * (NAK_MESSAGE_LEN - len(raw_msg)))
    return bytes([(ref_seq & 0xFF), (error_code & 0xFF)]) + padded_msg


def parse_ack_payload(payload: bytes) -> AckPayload:
    if len(payload) < 3:
        raise ValueError("ACK payload too short")
    ref_seq = payload[0]
    success = payload[1]

    if len(payload) >= (2 + ACK_DATA_MAX + 1):
        data_block = payload[2 : 2 + ACK_DATA_MAX]
        data_len = payload[2 + ACK_DATA_MAX]
    else:
        data_block = payload[2:]
        data_len = len(data_block)

    data_len = min(data_len, len(data_block), ACK_DATA_MAX)
    return AckPayload(ref_seq=ref_seq, success=success, data=bytes(data_block[:data_len]), data_len=data_len)


def parse_nak_payload(payload: bytes) -> NakPayload:
    if len(payload) < 2:
        raise ValueError("NAK payload too short")
    ref_seq = payload[0]
    error_code = payload[1]
    message_raw = payload[2:]
    null_pos = message_raw.find(0)
    if null_pos >= 0:
        message_raw = message_raw[:null_pos]
    message = message_raw.decode("utf-8", errors="replace")
    return NakPayload(ref_seq=ref_seq, error_code=error_code, message=message)


class FrameParser:
    """Incremental parser that matches firmware state machine behavior."""

    WAIT_SOF = 0
    TYPE = 1
    SEQ = 2
    LEN_LO = 3
    LEN_HI = 4
    PAYLOAD = 5
    CRC_LO = 6
    CRC_HI = 7
    EOF = 8

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.state = self.WAIT_SOF
        self.msg_type = 0
        self.seq = 0
        self.pay_len = 0
        self.payload = bytearray()
        self.crc_accum = 0xFFFF
        self.rx_crc = 0
        self.esc_pending = False

    def _crc_update(self, b: int) -> None:
        self.crc_accum = ((self.crc_accum << 8) ^ _CRC16_TABLE[((self.crc_accum >> 8) ^ b) & 0xFF]) & 0xFFFF

    def feed(self, raw: int) -> Optional[ParsedFrame]:
        b = raw & 0xFF

        if self.state not in (self.WAIT_SOF, self.EOF):
            if b == PROTO_SOF:
                # 프레임 중간 SOF: 지금 프레임 버리고 새 프레임 시작 (원본은 다음 프레임까지 잃었음)
                self.reset()
                self.state = self.TYPE
                return None
            if b == PROTO_ESC:
                self.esc_pending = True
                return None
            if self.esc_pending:
                b ^= 0x20
                self.esc_pending = False

        if self.state == self.WAIT_SOF:
            if b == PROTO_SOF:
                self.reset()
                self.state = self.TYPE
            return None

        if self.state == self.TYPE:
            self.msg_type = b
            self._crc_update(b)
            self.state = self.SEQ
            return None

        if self.state == self.SEQ:
            self.seq = b
            self._crc_update(b)
            self.state = self.LEN_LO
            return None

        if self.state == self.LEN_LO:
            self.pay_len = b
            self._crc_update(b)
            self.state = self.LEN_HI
            return None

        if self.state == self.LEN_HI:
            self.pay_len |= (b << 8)
            self._crc_update(b)
            if self.pay_len > PROTO_MAX_PAYLOAD:
                self.reset()
                return None
            self.payload.clear()
            self.state = self.PAYLOAD if self.pay_len > 0 else self.CRC_LO
            return None

        if self.state == self.PAYLOAD:
            self.payload.append(b)
            self._crc_update(b)
            if len(self.payload) >= self.pay_len:
                self.state = self.CRC_LO
            return None

        if self.state == self.CRC_LO:
            self.rx_crc = b
            self.state = self.CRC_HI
            return None

        if self.state == self.CRC_HI:
            self.rx_crc |= (b << 8)
            if self.rx_crc != self.crc_accum:
                self.reset()
                return None
            self.state = self.EOF
            return None

        if self.state == self.EOF:
            if b != PROTO_EOF:
                self.reset()
                return None
            out = ParsedFrame(self.msg_type, self.seq, bytes(self.payload))
            self.reset()
            return out

        self.reset()
        return None
