# CellGuard 펌웨어 인수 상태 (2026-10-19)

- 작성/구현: Yongho Ahn <nanhosoft@gmail.com>
- 펌웨어 `0.2.0` (부팅 자체점검 POST·`SELFTEST` 추가, `docs/self_test.md`), 프로토콜 `1.0`, 맵 `PCB2-20260918-R2`
- 현재 단계: **`SOFTWARE_TESTED`** — 아래 1단계만 완료. 2단계 이후는 사람이 실물에서 수행해야 하며 수행되지 않았다.

## 1. 빌드 결과 (`tools/build_firmware.sh`, arduino-cli 1.5.2, arduino:avr 1.8.8, avr-gcc 7.3.0)

| 구성 | FQBN | Flash | 전역 RAM | 프로젝트 소스 경고 |
|---|---|---:|---:|---|
| 기본 (Optiboot) | `arduino:avr:nano:cpu=atmega328` | 21 446 B / 30 720 B (69%) | 1 185 B / 2 048 B (57%) | 0 |
| 구형 부트로더 | `arduino:avr:nano:cpu=atmega328old` | 21 446 B (69%) | 1 185 B (57%) | 0 |
| 벤치 빌드 | `… -DCG_BENCH_BUILD=1` | 21 448 B (69%) | 1 185 B (57%) | 0 |

- 스택: `-fstack-usage` 기준 함수별 최대 39 B(`parseCommand`), 최악 호출 깊이 합계 약 300 B 이하 추정 → 남는 863 B 안에 들어감.
- 동적 메모리 할당/`String` 없음. 문자열 상수는 PROGMEM.
- 워치독: `WDTO_2S`. `.init3` 에서 `MCUSR` 저장·`wdt_disable()` — 구형 부트로더의 WDT 리셋 루프 방지 목적. Optiboot 는 `MCUSR` 를 지울 수 있음(`known_limitations.md` #17).
- 로그: `build_reports/*.log`, 요약 `build_reports/summary.txt`.

## 2. 자동 시험 결과

| 스위트 | 명령 | 결과 |
|---|---|---|
| C++ 호스트 단위시험 | `make -C tests/host test` | **56 tests, 512 checks, 0 failures** |
| Python: 넷리스트 대조 87, UART 트랜스크립트 10 (9개 파일 + 완결성) | `python3 -m pytest -q tests/python` | **97 passed** |
| Pi 수집기 (별도 저장소 `data-collector`, 이 시뮬레이터 사용) | `python3 -m pytest -q` | 해당 저장소 README 참조 |

### 명세 §14 테스트 그룹 대응

| 그룹 | 시험 |
|---|---|
| 핀맵 | `test_pinmap_netlist.py` — 모든 `//@pin`(22개, D/A ↔ U4_1 패드), `//@net`(54쌍), 셀별 탭 47k/43k·NTC·히터·595→ULN→포트 체인, 2핀 직렬 순서, **2핀↔8핀 짝 네트 부재(=가정)** 확인. `default_gates_lock_every_actuator` — 하네스 미검증 시 fault 잠금 |
| ADC | `adc_tap_divider_and_reference`(5.0V→raw 978, 포화≈5.23V, 1LSB≈5.1mV, gain/offset), `adc_cumulative_taps_to_cells`, `adc_tap_inversion_keeps_negative_value`, `adc_saturation_invalidates_dependent_cells`, `adc_aref_invalid_and_near_zero`, `cell_overvoltage_trips_even_when_idle` |
| NTC | `ntc_saturation_and_open_are_indistinguishable`(25°C=raw1023, 저온=단선 동일, 40/60°C 유효, 단락, AREF 이상), `heater_stops_when_ntc_becomes_unreadable`, `over_temperature_trip_only_for_valid_readings`, 트랜스크립트 06 |
| 측정 경로/NTC 이상 | `charge_requires_harness_map_verification`, `charge_with_disconnected_harness_trips_no_response`, `empty_pack_that_responds_keeps_charging`, `top_harness_unplugged_refuses_charge`, `harness_lost_while_charging_trips`, `normal_charge_ramp_is_not_a_step`, `ntc_short_blocks_and_trips_actuators`, `ntc_out_of_range_during_discharge_trips`, 트랜스크립트 08 |
| 안전 FSM | `charge_sequence_and_normal_stop`, `pack_overvoltage_trips_and_latches`, `watchdog_reset_boots_tripped`, `stalled_loop_trips_when_armed`, `aref_failure_locks_or_trips`, 트랜스크립트 02/03/07 |
| MOS/릴레이 | `boot_outputs_safe_and_oe_after_clear`(D9 HIGH, D8/D10 LOW), `charge_sequence…`(릴레이 → 50ms → MOS 순서), `per_actuator_gates_when_armed`(팩 릴레이 미검증 잠금) |
| 595/ULN | `shift_register_bit_order_every_bit`(bit n → Qn 전 비트, 74HC595 동작 모델), `pinmap_logical_cells_to_595_bits`, 부팅 시 임의 내용 → 0 래치 후 /OE enable |
| CRC/Parser | `crc_known_vector`(0x29B1), `rx_assembler_*`(CRLF, CRC 오류, 소문자, 192B 경계, 오버플로 후 복구, 중간 `$`), `parser_commands_and_ranges`, `sequence_duplicate_old_and_wrap`, `duplicate_reply_is_byte_identical`, 트랜스크립트 05 |
| Heartbeat | `heartbeat_timeout_and_refresh_rules`(ERR/중복 미갱신), `sync_turns_everything_off`, 트랜스크립트 04 |
| 동시성 | `charge_discharge_mutual_exclusion_and_deadtime`, `fault_injection_esr_leak_heat`(LEAK 2셀, HEAT 1셀, PWM≤128), `fault_timers_expire` |
| 전력/운용 | R17 미검증 시 충전 잠금(`per_actuator_gates_when_armed`), 4.80V/1.60V 정지 후 자동 재충전 금지(`LIMIT`), 5.05V/1.70V 래치 |
| 데이터 | `telemetry_rate_and_field_counts`(1Hz, 23/17/8/5 필드, seq 연속), `worst_case_frame_lengths_fit_192`, 전류·시간정합·스키마는 `data-collector` 시험 |
| 컴파일 | 위 1절 |

## 3. 최종 인수 표 (명세 §17)

| 단계 | 산출물 | 판정 | 상태 |
|---:|---|---|---|
| 1 | 코드 신규 작성, Arduino Nano 빌드 로그, 자동 테스트 | 에이전트 제출 | **완료** — 본 저장소, `build_reports/`, 2절 |
| 2 | PCB1/PCB2 실제 셀·포트·릴레이 접점, 퓨즈/전원/센서 실측 기록 | 사람이 실물에서 검증 | **미수행** — `calibration_and_bench_checklist.md` A–D |
| 3 | 실제 4셀 전압/NTC 계측 대조 및 소프트웨어 트립 작동 | 사람이 상주한 시험 | **미수행** — 체크리스트 C, E-1~E-4 |
| 4 | 셀별 고장 주입 요청/실측 반응/시간 라벨 검증 | 단계 2~3 통과 후 | **미수행** — 체크리스트 E-5, E-6 |
| 5 | NTC 단선 등 미해결 안전 문제와 독립 보호 보완 | 추가 설계/실물 조치 | **미해결** — `known_limitations.md` #4, #11, #19, #20 |
| 6 | 반복 데이터 수집 운영 | 독립 보호·위험 검토 후 결정 | **미승인** |

## 4. 사람이 확인해야 할 사실 (한 번에 정리)

| # | 질문 | 영향 |
|---:|---|---|
| 1 | 셀 보드 4장의 2핀/8핀 케이블이 각각 PCB2 어느 커넥터에 꽂히는가? | MAP 게이트 (ESR/LEAK/HEAT) |
| 2 | RLY2 의 2↔5 는 NO 인가 NC 인가? | POWER 게이트 (NC 면 하드웨어 수정 필요) |
| 3 | RLY1 (×4) 코일 ON 시 R1 이 삽입되는가? | ESR 게이트 |
| 4 | R17 실장값은 22Ω 5W 인가 10Ω 인가? | POWER 게이트, 충전 전류 기대값 |
| 5 | Q2/Q3/Q4 실장 부품·방향이 AO3400A/AO3401A 핀배열과 일치하는가? | POWER 게이트 |
| 6 | INA219 모듈을 확보했는가? 션트값과 설치 방향은? | Pi 전류 수집 (`data-collector`, 현재 null) |
| 7 | 히터용 독립 과열 차단(서멀 퓨즈/바이메탈 등)을 설치할 계획인가? | HEAT 게이트 |
| 8 | MP1584 두 모듈의 실제 출력 전압은? | V5 교정, NTC 환산 |
| 9 | 사용하는 Nano 의 부트로더 종류(Optiboot / Old)? | 워치독 리셋 판정 |
