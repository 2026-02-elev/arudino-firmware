# CellGuard Nano 펌웨어 (4셀 슈퍼커패시터 고장 모사 시스템)

- 작성/구현: **Yongho Ahn** <nanhosoft@gmail.com>
- 대상: Arduino Nano (ATmega328P, 16 MHz) — PCB2 `U4_1`
- 근거 명세: `CellGuard_신규에이전트용_독립_펌웨어_전체명세서_20261014` (CG-FW-SPEC-2026-10-14 v1.0), 원본 넷리스트 `reference/netlists/`
- 프로토콜: UART v1.0 — [`docs/uart_protocol.md`](docs/uart_protocol.md)
- 인수 상태: **`SOFTWARE_TESTED`** (컴파일 + 호스트 자동시험). 실물 검증(`BENCH_VERIFIED` 이후)은 수행되지 않음 — [`docs/acceptance_status.md`](docs/acceptance_status.md)

> **안전 고지.** 이 저장소는 처음부터 새로 작성한 펌웨어이며 이전 `CellGuard_Nano.ino` 와 호환되지 않는다.
> 기본 빌드는 **충전·방전·팩 릴레이·ESR·누설·히터 출력이 모두 잠긴 상태(`HARDWARE_LOCKED`)** 로 출고된다.
> 계측·텔레메트리·명령 파서는 동작한다. 잠금 해제는 사람이 실물 검증(`docs/calibration_and_bench_checklist.md`) 후
> `hardware_verification.h` 에 기록해야만 가능하다. 컴파일 성공이나 자동시험 통과는 실물 안전이나 무인 운용 승인을 뜻하지 않는다.

## 구성

```text
firmware/CellGuardNano/
  CellGuardNano.ino        setup()/loop() — 컨트롤러 연결만
  pinmap.h                 단일 진실원천: Arduino 핀 ↔ PCB2 패드 ↔ 넷, 595 비트, 셀 매핑 (넷리스트 자동 대조)
  hardware_verification.h  실물 검증 게이트 (기본 전부 0 = 잠금)
  calibration.h            교정 상수 (NOMINAL / MEASURED 분리)
  cg_config.h              버전, 임계값, 타이밍
  cg_controller.*          상태기계·보호·명령 처리·텔레메트리
  cg_measure.*             ADC 환산 (47k/43k 누적 탭, NTC 포화 품질, AREF 밴드갭 검사)
  cg_outputs.*             출력 구동 (595 시프트 순서, 안전 순서)
  cg_protocol.*, cg_crc16.* 프레임/CRC16/명령 파서
  cg_hal.h, cg_hal_avr.*   하드웨어 추상화 (AVR 구현, .init3 조기 안전 핀 설정)
tests/
  host/                    펌웨어 로직을 PC 에서 컴파일: 단위시험 + nano_host_sim(시뮬레이터)
  python/                  넷리스트 대조, 골든 트랜스크립트(프레임 CRC·필드 검사 포함)
  fixtures/*.transcript    정상·이상 UART 트랜스크립트
docs/                      hardware_pinmap, safety_states, uart_protocol, calibration_and_bench_checklist,
                           known_limitations, acceptance_status
reference/netlists/        PCB1/PCB2 원본 넷리스트 (2026-09-18, 변경 금지)
tools/                     build_firmware.sh, run_all_tests.sh
build_reports/             컴파일 로그 + Flash/RAM 사용량
```

## 하드웨어 없이 빌드·시험

### 1) 펌웨어 컴파일 (arduino-cli)

```bash
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8          # 외부 라이브러리 없음 (Arduino core 만 사용)

# 신형 Nano (Optiboot)
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 --warnings all firmware/CellGuardNano
# 구형 부트로더 Nano ("ATmega328P (Old Bootloader)")
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old firmware/CellGuardNano
# 세 구성 전부 + 로그/메모리 보고서 → build_reports/
tools/build_firmware.sh                              # ARDUINO_CLI=/path/to/arduino-cli 로 경로 지정 가능
```

Arduino IDE: `firmware/CellGuardNano/CellGuardNano.ino` 열기 → 보드 *Arduino Nano*, 프로세서 *ATmega328P* (또는 *Old Bootloader*).
현재 사용량: Flash 21.4 KB / 30 KB (69%), 전역 RAM 1185 B / 2048 B (57%) — `build_reports/summary.txt`.

벤치 빌드(단일 출력 펄스 시험 명령 `BENCH` 활성, 셀/부하 분리 상태 전용):

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 \
  --build-property "compiler.cpp.extra_flags=-DCG_BENCH_BUILD=1" firmware/CellGuardNano
```

### 2) 자동 시험 (g++ ≥ 7, Python ≥ 3.10)

```bash
pip install -r requirements-dev.txt
tools/run_all_tests.sh
# 개별 실행
make -C tests/host test                 # C++ 단위시험 (펌웨어 로직 + 가짜 HAL + 74HC595 모델)
python3 -m pytest -q tests/python       # 넷리스트 대조 / UART 트랜스크립트
```

### 3) 호스트 시뮬레이터 (SIMULATED DEVICE)

`make -C tests/host sim` 으로 만든 `tests/host/build/nano_host_sim` 은 펌웨어 로직을 표준입출력 UART 로 노출한다.
라즈베리파이 측 제어·수집 프로그램은 **별도 저장소 `2026-02-elev/data-collector`** 에 있으며, 이 시뮬레이터로 통합시험을 한다.
시뮬레이터 출력은 `CGV.flags` bit9(`HOST_SIM_BUILD`) 가 켜져 있어 수집기가 `source="synthetic"` 으로만 기록한다.

## 실물 연결 (사람이 감독하는 경우에만)

1. `docs/calibration_and_bench_checklist.md` A–D 를 순서대로 수행·기록.
2. Pi: 시리얼 콘솔 비활성화 (`raspi-config` → Interface Options → Serial Port: login shell **No**, serial hardware **Yes**), 40핀 리본 1번 방향 확인 후 연결.
3. 업로드 중에는 Pi UART 를 분리(D0/D1 은 USB 와 공유). USB 와 12V 를 동시에 쓸 때 역급전 절차 확인.
4. 수집·제어는 `data-collector` 의 `cg-collect` (monitor / run / shell). 액추에이션은 `--i-am-supervising` 없이는 수집기가 거부하고,
   펌웨어도 게이트가 잠겨 있으면 `ERR,HARDWARE_LOCKED`.

## 주요 설계 결정

| 항목 | 결정 |
|---|---|
| ADC 기준 | `analogRead()` 미사용. ADMUX REFS=00(외부 AREF) 고정, 내부 밴드갭으로 AREF 건전성 검사 |
| 셀 전압 | 누적 탭 4개의 차분. 음수는 클램프하지 않고 `TAP_INVERSION` 표시 |
| NTC | raw ≥ 1020 → `SATURATED_OR_OPEN`, 온도 `-32768`/null. 25°C 로 기록하지 않음 |
| 전류 | Nano 는 측정하지 않음. Pi INA219 별도, 미설치 시 `null` + `INA219_UNAVAILABLE` |
| 부팅 | `.init3` 에서 D9 HIGH, D7 HIGH, 나머지 액추에이터 LOW → 595 에 0 래치 후 /OE enable |
| 부팅 자체점검 | 출력 OFF 상태에서 5Hz 3샘플: AREF·탭 포화/역전/흔들림·NTC 단락·교정값 → `CGE SELF_TEST` PASS/WARN/FAIL. 실패는 LOCKED 래치(`SELFTEST` 재점검 통과 전까지 ARM 거부). `docs/self_test.md` |
| 하트비트 | ARMED/ACTIVE 에서 새로 실행된 OK 명령만 갱신, 5s → TRIP |
| 시퀀스 | 중복 seq 는 재실행 없이 동일 ACK, 오래된 seq 는 `OLDSEQ` (OFF/TRIP 은 항상 실행) |
| 게이트 | MAP / ESR 릴레이 / 팩 릴레이 / MOS / R17 / 열보호 — 컴파일 타임, UART 로 변경 불가. 충방전은 MAP(하네스·탭 경로)까지 요구 |
| 측정 경로 감시 | 충전 응답 없음(`CHARGE_NO_RESPONSE`), 탭 급락(`TAP_STEP`), 탭 역전 → TRIP |
| NTC 이상 | 단락/범위 밖 = 출력 거부·TRIP(`TEMP_SENSOR_FAULT`). 포화(저온=단선)는 히터만 차단 |
| 메모리 | 동적 할당·`String` 미사용, 문자열 PROGMEM, 이벤트 큐 12개 |

## 문서

- [firmware/commissioning/](firmware/commissioning/README.md) — 실물 시운전용 펌웨어 이력 0.1.1 → 0.1.6-LOAD-VERIFY (현재 실물 장착)

- [docs/hardware_pinmap.md](docs/hardware_pinmap.md) — 배선표, 실물 검증 전제, R17·NTC 결함, 단자 극성
- [docs/safety_states.md](docs/safety_states.md) — 상태기계, 임계값, 인터록, 경계값 시험, 미해결 위험
- [docs/uart_protocol.md](docs/uart_protocol.md) — CRC, 전체 프레임 정의, seq/중복/오류, 요청·명령·실물 구분
- [docs/calibration_and_bench_checklist.md](docs/calibration_and_bench_checklist.md) — 실물 검사 순서와 기록표
- [docs/self_test.md](docs/self_test.md) — 부팅 자체점검(POST)·`SELFTEST` 테스트 모드, 결과 비트, 점검 못 하는 것
- [docs/known_limitations.md](docs/known_limitations.md) — 필수 미해결 목록
- [docs/acceptance_status.md](docs/acceptance_status.md) — 빌드/시험 결과와 인수 단계 표
