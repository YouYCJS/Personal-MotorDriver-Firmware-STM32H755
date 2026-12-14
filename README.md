# MotorDriver-Firmware-STM32H755 (2026.12.11~)
**모터드라이버 제어 펌웨어 — ESP32-S3 → NUCLEO-H755ZI-Q 이식 (진행 중)**

> 파워보드: [48V-SinglePhase-DualMotorDriver-V3](https://github.com/YouYCJS/Personal-48V-SinglePhase-DualMotorDriver-V3) · 제어보드: [Nucleo Carrier V1](https://github.com/YouYCJS/Personal-MotorDriver-NucleoCarrier-V1)
> 연습 코드: [STM32F103 Practice](https://github.com/YouYCJS/RnD-STM32F103-Practice)
>
> ESP32-S3 에서 돌던 로터·스테이터 모터 제어 펌웨어(약 1.5만 줄)를 STM32H755(Cortex-M7 + M4 듀얼코어)로 옮기는 프로젝트입니다.
> 계산 부분은 그대로 두고, ESP 전용 부분(PWM · ADC · 콘솔 · USB)만 새로 쓰는 방식으로 진행합니다.

## 개요
- **보드**: NUCLEO-H755ZI-Q 를 [Nucleo Carrier V1](https://github.com/YouYCJS/Personal-MotorDriver-NucleoCarrier-V1) 에 꽂아 V3.5 파워보드를 구동
- **프로젝트**: STM32CubeIDE / CubeMX 듀얼코어 프로젝트 (`Nucleo_Carrier_V1.ioc`)
- **코어 나눔**: CM7(400MHz) = 모터 제어 + FreeRTOS, CM4 = PC 통신 · 디버깅(예정)
- **PC 연결**: ST-LINK 가상 COM 하나로 데이터 스트림 + 명령 (기존 ESP 는 포트 2개)

## 이식 방식

| 부분 | 처리 | 이유 |
|---|---|---|
| `dapp` · `phase` · `dapp_solve` · `dapp_resolver` | 거의 그대로 | 계산만 함 |
| `protocol` | 그대로 | PC 뷰어와 프레임 형식을 맞춰야 함 |
| `calibration` · `hbridge` | 계산은 그대로, 연결부만 수정 | |
| `port/` | **새로 씀** — ESP-IDF 이름(esp_log, esp_timer, freertos/…)을 STM32 쪽으로 이어 주는 얇은 층 | 기존 코드를 고치지 않고 빌드하려고 |
| PWM | **새로 씀** — ESP LEDC → HRTIM(스테이터) · TIM1 · TIM8(로터), 상보 출력 + 데드타임 | |
| ADC | **새로 씀** — ADC1~3 + DMA, PWM 주기에 맞춰 측정 | |
| 콘솔 · USB | 작은 명령 해석기 + 가상 COM 하나로 합침(`App/link`) | |
| 와이파이 · NVS | 없앰 / 플래시 한 칸으로 | Nucleo 에 와이파이 없음 |

## 안전 설계
- 켜면 **출력 16개 모두 꺼진 채(disarm)** 시작. 운전 명령은 `arm` 뒤에만 받음
- 파워보드의 차단 신호(nTRIP)를 HRTIM_FLT · TIM1/TIM8 BKIN 에 묶어 **CPU 와 상관없이 하드웨어로 PWM 정지**
- STOP ALL · 폴트 때 자동 disarm, 상태를 `STATE ARMED / DISARMED [이유]` 로 PC 에 알림
- 이 구조는 [F103 연습](https://github.com/YouYCJS/RnD-STM32F103-Practice)(BKIN 차단 · FreeRTOS 일 나누기)으로 먼저 검증

## PC 뷰어 (`UI_python_stm32/`)
기존 ESP 용 파이썬 뷰어를 포트 하나로 바꾼 판입니다.
- 실시간 그래프(PyQt6 + pyqtgraph), 파라미터 창, 운전 버튼(Reciprocating · Charge · DAB · STOP ALL · ARM/DISARM)
- **가짜 보드(`fake_board.py`)** 로 보드 없이 시험 가능 — 진짜와 같은 바이트 프레임을 주고받음
- 실행: `가짜보드로_실행.bat` (보드 없이) · `보드로_실행.bat` (포트 골라 연결)
```
uv venv .venv
uv pip install --python .venv/Scripts/python.exe -r requirements.txt
python dapp_plot_serial.py --sim         # 가짜 보드
python dapp_plot_serial.py --port COM5   # 진짜 보드
```

## 폴더
| 위치 | 내용 |
|---|---|
| `Nucleo_Carrier_V1.ioc` | CubeMX 설정 (핀 · 클럭 · 타이머) |
| `CM7/Core/` | CubeMX 가 만든 main · 인터럽트 · FreeRTOS 설정 |
| `CM7/App/` | 옮겨 온 제어 코드 (dapp · phase · hbridge · calibration · protocol · link · port) |
| `CM4/` | M4 코어 (아직 뼈대) |
| `Drivers/` · `Middlewares/` | ST HAL · CMSIS · FreeRTOS (CubeMX 가 넣은 것) |
| `_later_port/` | 다음 단계에서 옮길 파일 |
| `UI_python_stm32/` | PC 뷰어 |

## 진행 상황
- [x] CubeMX 뼈대(핀 32개 받침판과 같게), FreeRTOS
- [x] 제어 코드 복사 + ESP 대체 층(`port/`) — 빌드용 빈 함수 포함
- [x] PC 뷰어 포트 하나로 변경, 가짜 보드, arm/disarm
- [ ] 가상 COM printf · 링크 연결
- [ ] PWM 층(HRTIM · TIM1 · TIM8), ADC + DMA
- [ ] 보드에서 단계별 확인 → V3.5 연결

> 와이파이 설정값은 업로드하면서 비웠습니다(`CM7/App/dappem/dappem_global.c`).
