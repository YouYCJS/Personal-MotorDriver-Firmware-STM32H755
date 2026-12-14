"""가짜 보드 (STM32 판 펌웨어 흉내) — 보드 없이 뷰어를 시험하기 위한 것.

pyserial 의 Serial 과 같은 모양(read · write · flush · close · reset_input_buffer)이라
뷰어의 수신 스레드가 진짜 포트 대신 그대로 쓸 수 있다.
주고받는 것은 진짜와 똑같은 바이트 프레임(SOF · 바이트 채우기 · CRC16)이라 통신 규칙도 함께 검증된다.

보드 -> PC : MSG_DAPP_STREAM · MSG_ADC_DATA (200 µs 샘플, 16개씩 묶음)
             MSG_RESOLVER_DATA (4 샘플마다 1개) · MSG_TEMP_DATA (1초마다)
             MSG_CONSOLE_TEXT (명령 응답)
PC -> 보드 : MSG_CONSOLE_CMD (dap_set · charge_start · dab_start · recip_start · ... )

숫자는 그럴듯한 모양만 낸다(물리 모델 아님).
"""

from __future__ import annotations

import math
import random
import struct
import threading
import time

from protocol import FrameParser, MessageType, build_frame

SIM_PORT_NAME = "SIM (가짜 보드)"

SAMPLE_PERIOD_S = 200e-6
BATCH = 16
RESOLVER_DECIM = 4
MAX_CATCHUP_BATCHES = 64  # 뷰어가 잠깐 멈췄을 때 한꺼번에 몰아 만들 최대 묶음 수

DEFAULT_PARAMS = {
    "cmd_pos": "0", "cmd_vel": "0", "P_pos": "0", "P_vel": "0", "I_pos": "0", "I_vel": "0",
    "f_ext": "0", "V_Bat": "24", "dt": "0.0002", "mass": "1", "fric": "0", "sprn": "0",
    "l_stator": "0.001", "l_mover": "0.001", "r_stator": "0.1", "r_mover": "0.1",
    "i_amp_s": "1", "i_amp_m": "1", "freq_s": "50", "freq_m": "50", "gamma_": "0",
    "HB_th_s": "0", "HB_th_m": "0", "resolver_i_src": "1",
}


class FakeBoardSerial:
    """pyserial.Serial 흉내. 시간이 흐른 만큼 스트림 프레임을 만들어 읽기 버퍼에 쌓는다."""

    def __init__(self, timeout: float = 0.02) -> None:
        self.timeout = timeout
        self.is_open = True
        self._rx = bytearray()          # 보드 -> PC (뷰어가 read 로 가져감)
        self._lock = threading.Lock()
        self._parser = FrameParser()
        self._seq = 0
        self._t0 = time.perf_counter()
        self._sample_idx = 0            # 지금까지 만든 샘플 수
        self._last_temp_s = -1.0
        self._temp_c = 25.0
        self._x_res = 0.0
        self._v_res = 0.0
        self.params = dict(DEFAULT_PARAMS)
        self.saved_params = dict(DEFAULT_PARAMS)
        self.mode = "idle"              # idle · charge · dab · recip
        self.armed = False              # 켜면 꺼진 채 시작 (12-11 정함: arm 전까지 출력 16개 모두 꺼짐)
        self.mode_args: dict[str, float] = {}
        self.commands_seen: list[str] = []   # 시험용 기록
        self._say("I (fake) DAPPEM STM32 가짜 보드 시작. 'help' 로 명령 목록")
        self._say("I (fake) 전류 영점 측정 끝 (출력 꺼진 상태)")
        self._say_state()

    # ---- pyserial 과 같은 모양 ----
    def read(self, size: int = 1) -> bytes:
        deadline = time.perf_counter() + self.timeout
        while True:
            self._generate()
            with self._lock:
                if self._rx:
                    out = bytes(self._rx[:size])
                    del self._rx[:size]
                    return out
            if time.perf_counter() >= deadline:
                return b""
            time.sleep(0.002)

    def write(self, data: bytes) -> int:
        for b in data:
            frame = self._parser.feed(b)
            if frame is not None and frame.msg_type == int(MessageType.MSG_CONSOLE_CMD):
                self._handle_command(frame.payload.decode("utf-8", errors="replace").strip())
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        with self._lock:
            self._rx.clear()

    def close(self) -> None:
        self.is_open = False

    # ---- 보드 쪽 ----
    def _send(self, msg_type: int, payload: bytes) -> None:
        frame = build_frame(msg_type, self._seq, payload)
        self._seq = (self._seq + 1) & 0xFF
        with self._lock:
            self._rx.extend(frame)

    def _say(self, text: str) -> None:
        if not text.endswith("\n"):
            text += "\n"
        self._send(int(MessageType.MSG_CONSOLE_TEXT), text.encode("utf-8"))

    def _p(self, key: str, default: float = 0.0) -> float:
        try:
            return float(self.params.get(key, default))
        except ValueError:
            return default

    def _sample(self, t: float) -> tuple[list[float], list[float]]:
        """t 초의 (스트림 6값, ADC 4값)."""
        a = self.mode_args
        x = v = 0.0
        i = [0.0, 0.0, 0.0, 0.0]  # m0 m1 s0 s1
        if self.mode == "recip":
            amp, f, c = a["amp"], a["freq"], a["center"]
            w = 2 * math.pi * f
            if int(a["wave"]) == 1:  # 삼각파
                ph = (t * f) % 1.0
                tri = 4 * ph - 1 if ph < 0.5 else 3 - 4 * ph
                x = c + amp * tri
                v = amp * 4 * f * (1 if ph < 0.5 else -1)
            else:
                x = c + amp * math.sin(w * t)
                v = amp * w * math.cos(w * t)
            fs = self._p("freq_s", 50.0)
            ia = self._p("i_amp_s", 1.0)
            im = self._p("i_amp_m", 1.0)
            i = [im * math.cos(w * t), im * math.sin(w * t),
                 ia * math.sin(2 * math.pi * fs * t), ia * math.cos(2 * math.pi * fs * t)]
        elif self.mode == "charge":
            i[2] = a["amp_a"] * math.sin(2 * math.pi * a["freq_a"] * t) if a["en_a"] else 0.0
            i[3] = a["amp_b"] * math.sin(2 * math.pi * a["freq_b"] * t) if a["en_b"] else 0.0
            rect = abs(i[2]) * 0.3 if a["rect"] else 0.0
            i[0] = rect if a["en_ma"] else 0.0
            i[1] = rect if a["en_mb"] else 0.0
        elif self.mode == "dab":
            w = 2 * math.pi * a["freq"]
            ph = math.radians(a["phase"])
            i[2] = a["amp_s"] * math.sin(w * t) if a["en_sa"] else 0.0
            i[3] = a["amp_s"] * math.cos(w * t) if a["en_sb"] else 0.0
            i[0] = a["amp_m"] * math.sin(w * t - ph) if a["en_ma"] else 0.0
            i[1] = a["amp_m"] * math.cos(w * t - ph) if a["en_mb"] else 0.0
        adc = [i[0] + random.gauss(0, 0.02), i[1] + random.gauss(0, 0.02),
               i[2] + random.gauss(0, 0.02), i[3] + random.gauss(0, 0.02)]
        return [x, v, i[0], i[1], i[2], i[3]], adc

    def _generate(self) -> None:
        now = time.perf_counter() - self._t0
        due = int(now / SAMPLE_PERIOD_S)
        batches = (due - self._sample_idx) // BATCH
        if batches <= 0:
            return
        if batches > MAX_CATCHUP_BATCHES:  # 너무 밀렸으면 건너뜀(진짜 보드도 버퍼가 차면 버림)
            self._sample_idx = due - MAX_CATCHUP_BATCHES * BATCH
            batches = MAX_CATCHUP_BATCHES
        for _ in range(batches):
            stream = bytearray()
            adc = bytearray()
            res = bytearray()
            for k in range(BATCH):
                n = self._sample_idx + k
                t = n * SAMPLE_PERIOD_S
                s, a = self._sample(t)
                stream += struct.pack("<6f", *s)
                adc += struct.pack("<4f", *a)
                if n % RESOLVER_DECIM == 0:
                    # 리졸버 추정은 조금 늦고 흔들리게
                    self._x_res += 0.3 * (s[0] - self._x_res)
                    self._v_res += 0.3 * (s[1] - self._v_res)
                    res += struct.pack("<2f", self._x_res + random.gauss(0, 1e-4), self._v_res)
            self._sample_idx += BATCH
            self._send(int(MessageType.MSG_DAPP_STREAM), bytes(stream))
            self._send(int(MessageType.MSG_ADC_DATA), bytes(adc))
            if res:
                self._send(int(MessageType.MSG_RESOLVER_DATA), bytes(res))
        sec = self._sample_idx * SAMPLE_PERIOD_S
        if sec - self._last_temp_s >= 1.0:
            self._last_temp_s = sec
            target = 45.0 if self.mode != "idle" else 25.0
            self._temp_c += 0.1 * (target - self._temp_c)
            self._send(int(MessageType.MSG_TEMP_DATA), struct.pack("<f", self._temp_c + random.gauss(0, 0.05)))

    # ---- 명령 ----
    def _handle_command(self, line: str) -> None:
        if not line:
            return
        self.commands_seen.append(line)
        argv = line.split()
        cmd, args = argv[0], argv[1:]
        try:
            handler = getattr(self, f"_cmd_{cmd}", None)
            if handler is None:
                self._say(f"Unrecognized command: {cmd}")
                return
            handler(args)
        except (ValueError, IndexError, KeyError) as exc:
            self._say(f"E (fake) {cmd}: 인자 오류 ({exc})")

    def _cmd_help(self, args: list[str]) -> None:
        names = sorted(n[5:] for n in dir(self) if n.startswith("_cmd_"))
        self._say("명령: " + " ".join(names))

    def _cmd_version(self, args: list[str]) -> None:
        self._say("DAPPEM STM32H755 (가짜 보드 시뮬레이터)")

    def _cmd_dap_set(self, args: list[str]) -> None:
        if len(args) % 2:
            raise ValueError("이름 값 짝이 안 맞음")
        for k, v in zip(args[0::2], args[1::2]):
            float(v)
            self.params[k] = v
        self._say(f"I (fake) dap_set {len(args) // 2}개 적용")

    def _cmd_dap_get(self, args: list[str]) -> None:
        keys = args if args and args != ["*"] else sorted(self.params)
        self._say("\n".join(f"{k} = {self.params.get(k, '?')}" for k in keys))

    def _cmd_dap_save(self, args: list[str]) -> None:
        self.saved_params = dict(self.params)
        self._say(f"I (fake) 파라미터 {len(self.saved_params)}개 저장")

    def _cmd_dap_saved(self, args: list[str]) -> None:
        self._say("저장된 값:\n" + "\n".join(f"{k} = {v}" for k, v in sorted(self.saved_params.items())))

    def _cmd_restart(self, args: list[str]) -> None:
        self.mode = "idle"
        self.armed = False
        self.params = dict(self.saved_params)
        self._say("I (fake) 다시 시작함 (출력 꺼짐, 저장값 불러옴)")
        self._say_state()

    def _cmd_cal_resistance(self, args: list[str]) -> None:
        self._say("I (fake) 저항 측정: stator 0.102 ohm, mover 0.098 ohm (가짜 값)")

    def _cmd_charge_start(self, args: list[str]) -> None:
        if not self._require_armed("charge_start"):
            return
        if len(args) != 9:
            raise ValueError("인자 9개 필요")
        self.mode = "charge"
        self.mode_args = {
            "en_a": int(args[0]), "amp_a": float(args[1]), "freq_a": float(args[2]),
            "en_b": int(args[3]), "amp_b": float(args[4]), "freq_b": float(args[5]),
            "rect": int(args[6]), "en_ma": int(args[7]), "en_mb": int(args[8]),
        }
        self._say(f"I (fake) charge 시작 {self.mode_args}")

    def _cmd_charge_stop(self, args: list[str]) -> None:
        self._stop("charge")

    def _cmd_dab_start(self, args: list[str]) -> None:
        if not self._require_armed("dab_start"):
            return
        if len(args) != 8:
            raise ValueError("인자 8개 필요")
        self.mode = "dab"
        self.mode_args = {
            "en_sa": int(args[0]), "en_sb": int(args[1]), "en_ma": int(args[2]), "en_mb": int(args[3]),
            "amp_s": float(args[4]), "amp_m": float(args[5]), "freq": float(args[6]), "phase": float(args[7]),
        }
        self._say(f"I (fake) DAB 시작 {self.mode_args}")

    def _cmd_dab_stop(self, args: list[str]) -> None:
        self._stop("dab")

    def _cmd_recip_start(self, args: list[str]) -> None:
        if not self._require_armed("recip_start"):
            return
        if len(args) != 4:
            raise ValueError("인자 4개 필요")
        amp, freq = float(args[0]), float(args[1])
        if amp <= 0 or freq <= 0:
            raise ValueError("진폭 · 주파수는 0보다 커야 함")
        self.mode = "recip"
        self.mode_args = {"amp": amp, "freq": freq, "center": float(args[2]), "wave": int(args[3])}
        self._say(f"I (fake) 왕복 운동 시작 {self.mode_args}")

    def _cmd_recip_stop(self, args: list[str]) -> None:
        self._stop("recip")

    def _stop(self, name: str) -> None:
        if self.mode == name:
            self.mode = "idle"
            self._say(f"I (fake) {name} 멈춤 (PWM 끔)")
        else:
            self._say(f"W (fake) {name} 는 돌고 있지 않음 (지금: {self.mode})")

    # ---- 출력 허가(arm) ----
    # 보드 -> PC 상태 줄 약속: "STATE ARMED" 또는 "STATE DISARMED" (+ 이유). 뷰어가 이 줄로 표시를 바꾼다
    def _say_state(self, reason: str = "") -> None:
        line = "STATE ARMED" if self.armed else "STATE DISARMED"
        self._say(f"{line} {reason}".rstrip())

    def _require_armed(self, name: str) -> bool:
        if not self.armed:
            self._say(f"E (fake) {name}: 출력이 꺼져 있음. 먼저 arm")
        return self.armed

    def _cmd_arm(self, args: list[str]) -> None:
        self.armed = True
        self._say("I (fake) 출력 허가 (PWM 켤 수 있음)")
        self._say_state()

    def _cmd_disarm(self, args: list[str]) -> None:
        self.armed = False
        self.mode = "idle"
        self._say("I (fake) 출력 16개 모두 꺼짐")
        self._say_state()

    def _cmd_state(self, args: list[str]) -> None:
        self._say_state(f"mode={self.mode}")

    def _cmd_sim_fault(self, args: list[str]) -> None:
        """시험용: 과전류 · nTRIP 같은 폴트를 흉내 냄 -> 출력 꺼지고 다시 arm 해야 함."""
        why = args[0] if args else "overcurrent"
        self.armed = False
        self.mode = "idle"
        self._say(f"E (fake) 폴트: {why} -> 출력 꺼짐. 다시 돌리려면 arm")
        self._say_state(f"fault={why}")
