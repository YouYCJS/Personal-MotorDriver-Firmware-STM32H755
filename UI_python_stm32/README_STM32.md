# UI_python_stm32 — STM32 판 DAPP 뷰어 (포트 하나)
원본: `Desktop\CODE\2026.06.24\UI_python` (고치지 않음). 2026-12-11 복사해서 고침.

## 무엇이 다른가
- 원본은 **스트림 포트 + 콘솔 포트** 두 개. STM32(NUCLEO-H755ZI-Q)는 ST-LINK 가상 COM 하나뿐
- 그래서 콘솔 명령도 프레임에 실어 같은 포트로 보냄: `MSG_CONSOLE_CMD 0x50`(PC→보드), `MSG_CONSOLE_TEXT 0x51`(보드→PC). 펌웨어 짝은 `CM7\App\link\app_link.c`
- 명령 창에 원본 C++ 뷰어(UI_cpp)에만 있던 운전 버튼을 넣음: Reciprocating · Charge · DAB 시작/정지, **STOP ALL**, Save/Show NVS, Measure Resistance, Restart, 명령 직접 입력
- 온도(`MSG_TEMP_DATA 0x44`)를 본창 위 숫자줄에 표시
- 포트 목록 맨 끝 **`SIM (가짜 보드)`** → 보드 없이 시험 (`fake_board.py`). 진짜와 같은 바이트 프레임을 주고받아 통신 규칙도 같이 검증됨

## 실행
- 더블클릭: `가짜보드로_실행.bat` (보드 없이) · `보드로_실행.bat` (포트 골라 연결)
- 이 노트북 전용 환경: `.venv` (2026-12-11 uv 로 만듦, PyQt6 6.12 · pyqtgraph 0.14 · numpy 2.5 · pyserial 3.5). 다른 PC 는 `uv venv .venv` 뒤 `uv pip install --python .venv/Scripts/python.exe -r requirements.txt`
```
python dapp_plot_serial.py --sim            # 가짜 보드
python dapp_plot_serial.py --port COM5      # 진짜 보드 (기본 4,000,000 bps)
```
필요 패키지: `requirements.txt` (pyserial · PyQt6 · pyqtgraph · numpy)

## 확인 못 한 것
- 데이터 양이 초당 약 220 kB (가짜 보드로 잼) → 약 2.2 Mbps 이상 필요. ST-LINK 가상 COM 이 이 속도를 버티는지는 보드에서 확인
- 펌웨어 쪽 USART3 연결(`app_link_port_write`)은 6단계에서 구현. 지금은 빈 함수

## 출력 허가 (arm / disarm) — 2026-12-11 추가
- 보드는 켜면 **출력 16개 모두 꺼진 채** 시작한다. 운전 명령(recip/charge/dab_start)은 arm 뒤에만 받는다
- 파라미터 창 둘째 줄: 초록 **시작 (ARM)** · 빨강 **정지 (DISARM)** · 상태 표시(회색 꺼짐 / 초록 켜짐 / 주황 폴트)
- STOP ALL 도 disarm 을 보낸다
- 보드 → PC 약속: 텍스트 줄 `STATE ARMED` 또는 `STATE DISARMED [이유]` (예: `fault=overcurrent`). 연결하면 뷰어가 `state` 를 물어본다
- 명령: `arm` `disarm` `state`, 가짜 보드 시험용 `sim_fault <이유>`

## 한 창으로 합침 — 2026-12-11
- 예전엔 그래프 창과 파라미터/운전 창이 따로 떴음 → 이제 한 창: 왼쪽 그래프 | 오른쪽 제어판
- 제어판: 위 도구줄 두 줄(저장 · 저항 측정 · 재시작 / 시작 · 정지 · 상태), 가운데 파라미터, 아래 탭 Run · Console Log
- 가운데 경계는 끌어서 넓이 조절. 본창 위 '제어판' 버튼으로 숨기기/보이기 (`--hide-control` 이면 숨긴 채 시작)
