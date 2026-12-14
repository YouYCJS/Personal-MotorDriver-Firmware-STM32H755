"""Serial UI device for ESP32 protocol send/receive.

Usage examples:
    python UI_python/ui_serial_device.py --port COM3 --baud 115200 --listen
    python UI_python/ui_serial_device.py --port COM3 --send-adc 0.1 0.2 0.3 0.4
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass

import serial
from Viewer_sub_para_UI import Ui_SubWindow

from protocol import (
    FrameParser,
    MessageType,
    ParsedFrame,
    build_ack_payload,
    build_frame,
    build_nak_payload,
    parse_ack_payload,
    parse_nak_payload,
)

@dataclass
class Parameter:
    # 명령/외력
    Cmd_pos:     float = 0.0
    Cmd_vel:     float = 0.0
    Force_ext:   float = 0.0

    # 전기 파라미터
    frequency_S: float = 50.0
    frequency_M: float = 50.0
    dt:          float = 2.0e-4         # 200 µs
    V_B:         float = 16.0
    th:          float = 0.025
    i_amp_s:     float = 10.0
    i_amp_m:     float = 10.0
    l_stator:    float = 0.007
    l_mover:     float = 0.007
    r_stator:    float = 1.11
    r_mover:     float = 1.11

    # 기계 파라미터
    mass:        float = 5.0
    fric:        float = 1.0
    sprn:        float = 0.0

    # 결합/공간파수
    C_cpl:       float = 0.6
    k_cpl:       float = 200.0

    P_pos:       float = 0.4
    P_vel:       float = 2.0


@dataclass
class UiSerialDevice:
    port: str
    baud: int
    timeout_s: float = 0.05

    def __post_init__(self) -> None:
        self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout_s)
        self._parser = FrameParser()
        self._seq = 0

    def close(self) -> None:
        self._ser.close()

    def send_payload(self, msg_type: int, payload: bytes) -> int:
        seq = self._seq & 0xFF
        self._seq = (self._seq + 1) & 0xFF
        frame = build_frame(msg_type, seq, payload)
        self._ser.write(frame)
        self._ser.flush()
        return seq

    def send_adc_data(self, ch0: float, ch1: float, ch2: float, ch3: float) -> int:
        payload = struct.pack("<ffff", ch0, ch1, ch2, ch3)
        return self.send_payload(MessageType.MSG_ADC_DATA, payload)

    def send_ack(self, ref_seq: int, success: int = 1, data: bytes = b"") -> int:
        payload = build_ack_payload(ref_seq=ref_seq, success=success, data=data)
        return self.send_payload(MessageType.MSG_ACK, payload)

    def send_nak(self, ref_seq: int, error_code: int = 0x21, message: str = "BAD_PAYLOAD") -> int:
        payload = build_nak_payload(ref_seq=ref_seq, error_code=error_code, message=message)
        return self.send_payload(MessageType.MSG_NAK, payload)

    def read_frame(self, deadline_s: float = 1.0) -> ParsedFrame | None:
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            chunk = self._ser.read(64)
            if not chunk:
                continue
            for b in chunk:
                parsed = self._parser.feed(b)
                if parsed is not None:
                    return parsed
        return None

    def listen_forever(self) -> None:
        while True:
            chunk = self._ser.read(128)
            if not chunk:
                continue
            for b in chunk:
                parsed = self._parser.feed(b)
                if parsed is None:
                    continue
                print(
                    f"RX type=0x{parsed.msg_type:02X} seq={parsed.seq} "
                    f"len={len(parsed.payload)} payload={parsed.payload.hex()}"
                )

    def wait_for_ack_or_nak(self, ref_seq: int, timeout_s: float) -> bool | None:
        frame = self.read_frame(deadline_s=timeout_s)
        if frame is None:
            return None

        if frame.msg_type == int(MessageType.MSG_ACK):
            ack = parse_ack_payload(frame.payload)
            if ack.ref_seq == ref_seq:
                print(
                    f"ACK ref_seq={ack.ref_seq} success={ack.success} "
                    f"data_len={ack.data_len} data={ack.data.hex()}"
                )
                return bool(ack.success)
            print(f"ACK for different seq: {ack.ref_seq} (expected {ref_seq})")
            return None

        if frame.msg_type == int(MessageType.MSG_NAK):
            nak = parse_nak_payload(frame.payload)
            if nak.ref_seq == ref_seq:
                print(
                    f"NAK ref_seq={nak.ref_seq} error=0x{nak.error_code:02X} "
                    f"message='{nak.message}'"
                )
                return False
            print(f"NAK for different seq: {nak.ref_seq} (expected {ref_seq})")
            return None

        print(
            f"RX type=0x{frame.msg_type:02X} seq={frame.seq} "
            f"len={len(frame.payload)} payload={frame.payload.hex()}"
        )
        return None

    def listen_with_auto_reply(self, auto_reply: str, nak_code: int, nak_message: str) -> None:
        while True:
            frame = self.read_frame(deadline_s=1.0)
            if frame is None:
                continue

            if frame.msg_type == int(MessageType.MSG_ACK):
                ack = parse_ack_payload(frame.payload)
                print(
                    f"RX ACK ref_seq={ack.ref_seq} success={ack.success} "
                    f"data_len={ack.data_len}"
                )
                continue

            if frame.msg_type == int(MessageType.MSG_NAK):
                nak = parse_nak_payload(frame.payload)
                print(
                    f"RX NAK ref_seq={nak.ref_seq} error=0x{nak.error_code:02X} "
                    f"message='{nak.message}'"
                )
                continue

            print(
                f"RX type=0x{frame.msg_type:02X} seq={frame.seq} "
                f"len={len(frame.payload)} payload={frame.payload.hex()}"
            )

            if auto_reply == "ack":
                tx_seq = self.send_ack(ref_seq=frame.seq, success=1)
                print(f"TX ACK seq={tx_seq} ref_seq={frame.seq}")
            elif auto_reply == "nak":
                tx_seq = self.send_nak(ref_seq=frame.seq, error_code=nak_code, message=nak_message)
                print(f"TX NAK seq={tx_seq} ref_seq={frame.seq} error=0x{nak_code:02X}")


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ESP32 protocol serial UI device")
    p.add_argument("--port", required=True, help="Serial port, e.g. COM3")
    p.add_argument("--baud", type=int, default=115200, help="Serial baud")
    p.add_argument("--listen", action="store_true", help="Listen and print received frames")
    p.add_argument(
        "--send-adc",
        nargs=4,
        type=float,
        metavar=("CH0", "CH1", "CH2", "CH3"),
        help="Send one MSG_ADC_DATA frame with 4 float current values",
    )
    p.add_argument("--wait-ack", action="store_true", help="Wait for ACK/NAK after sending")
    p.add_argument("--ack-timeout", type=float, default=1.0, help="ACK/NAK wait timeout in seconds")
    p.add_argument(
        "--auto-reply",
        choices=["none", "ack", "nak"],
        default="none",
        help="Automatically reply to non-ACK/NAK frames while listening",
    )
    p.add_argument("--nak-code", type=lambda v: int(v, 0), default=0x21, help="NAK error code for --auto-reply nak")
    p.add_argument("--nak-message", default="BAD_PAYLOAD", help="NAK message for --auto-reply nak")
    return p.parse_args()


def main() -> int:
    args = _parse_args()

    ui = UiSerialDevice(args.port, args.baud)
    try:
        if args.send_adc is not None:
            seq = ui.send_adc_data(*args.send_adc)
            print(f"TX MSG_ADC_DATA seq={seq} values={args.send_adc}")
            if args.wait_ack:
                ack_result = ui.wait_for_ack_or_nak(ref_seq=seq, timeout_s=args.ack_timeout)
                if ack_result is None:
                    print("No ACK/NAK matched the sent sequence within timeout")
                elif ack_result:
                    print("ACK result: success")
                else:
                    print("ACK result: failure (NAK or success=0)")

        if args.listen:
            ui.listen_with_auto_reply(args.auto_reply, args.nak_code, args.nak_message)
        elif args.send_adc is not None:
            frame = ui.read_frame(deadline_s=0.5)
            if frame is not None:
                print(
                    f"RX type=0x{frame.msg_type:02X} seq={frame.seq} "
                    f"len={len(frame.payload)} payload={frame.payload.hex()}"
                )

    except KeyboardInterrupt:
        print("stopped")
    finally:
        ui.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
