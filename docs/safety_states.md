# CellGuard 펌웨어 안전 상태기계·임계값·인터록

- 작성/구현: Yongho Ahn <nanhosoft@gmail.com>
- 구현: `firmware/CellGuardNano/cg_controller.cpp`, 상수 `cg_config.h`, 게이트 `hardware_verification.h`
- 시험: `tests/host/test_main.cpp` (42 케이스), `tests/fixtures/*.transcript` (UART 골든 트랜스크립트)

> 이 문서의 수치는 펌웨어 명세 §10 의 **초기 제안값**이다. 소프트웨어 보호는 MCU 가 멈추거나 MOSFET 이 단락 고장 나면 무력하다.
> **무인 충·방전/히터 운용 승인이 아니다.**

## 1. 상태기계

```text
POWER_ON/RESET
  └─ .init3 : 모든 액추에이터 핀 안전 레벨 (D9 HIGH, D7 HIGH, 나머지 LOW), MCUSR 저장, WDT 정지
     └─ BOOT_SAFE : 595 에 0 시프트·래치 → /OE LOW, CGV + BOOT 이벤트
        └─ SELF_TEST : 자체점검(POST) 5Hz 샘플 3회 (AREF 밴드갭, 탭 포화·역전·안정성, NTC, 교정 상수)
            │           → CGE SELF_TEST (PASS / WARN / FAIL), docs/self_test.md
            ├─ 워치독 리셋 플래그 → TRIPPED(WATCHDOG_RESET)
            ├─ 브라운아웃(전원투입 아님) → TRIPPED(BROWNOUT_RESET)
            └─ LOCKED  : 측정 오류, 자체점검 실패(래치, SELFTEST 통과 전까지) 또는 모든 게이트 잠김(기본 빌드)
                         — 구동 명령 거부, 텔레메트리는 동작
               READY   : 측정 유효 + 최소 1개 게이트 해제(또는 벤치 빌드), 출력 OFF
                 └─ ARM (SYNC 이후) ─▶ ARMED : 출력 OFF, 하트비트 감시 시작
                      └─ CHARGE/DISCHARGE/ESR/LEAK/HEAT ─▶ ACTIVE
                           ├─ 정상 한계(4.80V/1.60V/0.35V/52°C/최대시간) → 해당 출력 OFF, ARMED 유지, 자동 재개 없음
                           ├─ OFF / SYNC → 모든 출력 OFF, READY
                           └─ 이상 → TRIPPED
TRIPPED : 모든 출력 OFF + 원인 코드 래치. 조건 정상 + 명시적 RESET → READY/LOCKED (ARM 아님)
READY/LOCKED --SELFTEST--> SELF_TEST (출력 모두 OFF 일 때만) → READY/LOCKED
```

- `ARM` 은 출력을 켜지 않는다. 출력은 별도 명령으로만 켜진다.
- `OFF`, `TRIP` 은 상태/seq 오류와 무관하게 항상 실행된다(멱등).
- `SYNC` 는 모든 출력을 끄고 ARM 을 파기한다 (Pi 재연결 시 안전한 시작점).
- STOPPED 별도 상태는 두지 않는다: 정상 한계 정지는 ARMED 로 돌아가며 정지 사유는 `CGE` 이벤트(`*_STOP,…,PACK_LIMIT` 등)로 남는다.

## 2. 보호 판정 (매 5Hz 샘플 직후, 필터 지연 없음)

샘플: 채널마다 mux 변경 후 1회 버림 + 4회 평균 (밴드갭은 3회 버림). 한 주기 약 5ms.

| 우선순위 | 조건 | 적용 상태 | 동작 |
|---:|---|---|---|
| 1 | AREF 밴드갭 raw ∉ [380,540] | ARMED/ACTIVE | TRIP `AREF_INVALID` (READY 에서는 LOCKED) |
| 2 | 탭 ADC raw ≥ 1020 (포화) | SELF_TEST 이후 전부 | TRIP `ADC_SATURATED` (≥5.23V 탭 → 5.05V 한계 초과) |
| 3 | 팩 ≥ 5.05V | 전부 | TRIP `PACK_OV` |
| 4 | 임의 셀(유효) ≥ 1.70V | 전부 | TRIP `CELL_OV` |
| 5 | 탭 역전 `tap[i] < tap[i-1] − 50mV` | ARMED/ACTIVE | TRIP `TAP_INVERSION` (READY 에서는 LOCKED) |
| 6 | VALID 온도 ≥ 60°C | 전부 | TRIP `OVER_TEMP` |
| 6a | 출력 ON 중 임의 셀 NTC `SHORT_OR_LOW`/`ADC_INVALID` (구별 가능한 센서 이상) | ACTIVE | TRIP `TEMP_SENSOR_FAULT` |
| 6b | 충전 중 임의 탭이 200ms 사이 300mV 초과 하강 | ACTIVE(충전) | TRIP `TAP_STEP` |
| 6c | 팩 < 1.0V 에서 충전 시작 후 3s 안에 +100mV 미만 | ACTIVE(충전) | TRIP `CHARGE_NO_RESPONSE` |
| 7 | 충전 중 팩 ≥ 4.80V | ACTIVE | 충전 정지 `PACK_LIMIT`, 재개 없음 |
| 8 | 충전 중 임의 셀 ≥ 1.60V | ACTIVE | 충전 정지 `CELL_LIMIT` |
| 9 | 방전 중 임의 셀 ≤ 0.35V | ACTIVE | 방전 정지 `CELL_UNDERVOLTAGE` |
| 10 | 히터 셀 온도 품질 ≠ VALID | ACTIVE | 해당 히터 정지 `TEMP_INVALID` |
| 11 | 히터 셀 VALID 온도 ≥ 52°C | ACTIVE | 해당 히터 정지 `TEMP_SOFT_LIMIT` |

타이머 (매 루프):

| 조건 | 동작 |
|---|---|
| ARMED/ACTIVE 에서 유효 하트비트 5s 없음 | TRIP `HEARTBEAT_TIMEOUT` |
| ARMED/ACTIVE 에서 샘플 간격 > 600ms (루프 정지) | TRIP `STALE_SAMPLE` |
| 충전/방전 연속 900s | 정지 `TIMEOUT` |
| ESR 600s / LEAK 1800s / HEAT 300s / BENCH 5s | 해당 출력 정지 `TIMEOUT` |
| 충전·방전 동시 명령 감지 (불변식) | TRIP `INTERNAL` |
| 워치독 2s (`WDTO_2S`) 미갱신 | MCU 리셋 → 부팅 시 TRIPPED(`WATCHDOG_RESET`) |

`RESET` 해제 조건: 측정 오류 비트 없음, 팩 < 5.05V, 모든 셀 유효 && < 1.70V, VALID 온도 모두 < 45°C.

## 3. 액추에이터 인터록

| 출력 | 켜기 조건 | 추가 제약 |
|---|---|---|
| CHARGE | ARMED, `POWER` 게이트(**하네스 매핑**+팩 릴레이+MOS+R17 검증), 측정 유효, 구별 가능한 NTC 이상 없음, 팩 < 4.80V, 셀 < 1.60V | DISCHARGE/BENCH 와 배타, 방향 전환 dead-time 200ms, 응답·탭 급락 감시 |
| DISCHARGE | ARMED, `POWER` 게이트, 측정 유효, 구별 가능한 NTC 이상 없음, 모든 셀 > 0.35V | CHARGE 와 배타, dead-time 200ms |
| 팩 릴레이 | CHARGE/DISCHARGE 시퀀서만 제어 | 릴레이 ON → 50ms 후 MOS ON / MOS OFF → 50ms 후 릴레이 OFF |
| ESR | ARMED, `MAP` + `ESR_RELAY` 게이트, 측정 유효, 구별 가능한 NTC 이상 없음 | 셀별 600s |
| LEAK | ARMED, `MAP` 게이트, 측정 유효, 구별 가능한 NTC 이상 없음 | 동시 최대 2셀, 셀별 1800s |
| HEAT | ARMED, `MAP` + `THERMAL_PROTECTION` 게이트, 측정 유효, 해당 셀 온도 VALID 이고 < 52°C | 동시 1셀, PWM ≤ 128, 300s, PWM 변경은 시간 연장 안 함 |
| BENCH | 벤치 빌드 전용, ARMED, 다른 출력 모두 OFF | 단일 채널, 5s 펄스 |

- 끄는 방향의 명령(`CHARGE,0`, `ESR,n,0`, `HEAT,n,0` …)은 게이트·상태와 무관하게 항상 수락.
- 출력 갱신 순서: 끄는 전력 출력 → 릴레이/595/히터 → 켜는 전력 출력. 매 상태 변경과 trip 시 595 를 다시 0 으로 쓴다.
- `charge/discharge/relay/esrMask/leakMask/heat` 보고값은 **명령값**이다. 물리 피드백 회로가 없으므로 "명령상 OPEN = 물리적 OPEN" 으로 취급하지 않는다.

## 3a. 측정 경로(하네스) 검증과 충전

8핀 하네스나 47k/43k 탭 분압이 끊기면 43k 풀다운 때문에 해당 탭은 **0V 로 읽힌다**. 충전 정지 조건(4.80V/1.60V)은 영원히 오지 않으므로 다음을 모두 적용한다.

1. **게이트:** `POWER` 게이트는 `CG_HW_MAP_VERIFIED`(셀별 2핀·8핀 하네스 및 탭 경로 검증)를 포함한다. 하네스 미검증이면 모든 액추에이터가 잠겨 ARM 자체가 거부된다.
2. **부분 이탈:** 최상단(H1_1)·중간 탭이 빠지면 탭 역전 → ARM/충전 거부(`MEAS_INVALID`), ARMED 중이면 TRIP. 최하단(H_1)이 빠지면 cell2 가 두 셀 합으로 보여 1.60V 정지가 **일찍** 일어난다(안전 방향).
3. **전체 이탈(시작 전):** 모든 탭 0V 는 빈 팩과 구분되지 않는다(`PACK_NEAR_ZERO` 경고). 충전은 시작되지만 팩 < 1.0V 에서 시작하면 3s 안에 +100mV 응답이 없을 때 `CHARGE_NO_RESPONSE` 로 래치. (이상 22Ω/1.25F 기준 0V→2s ≈ +350mV; R17 실장값·ESR 에 따라 실측 확인 필요)
4. **충전 중 이탈:** 임의 탭 300mV/200ms 초과 하강 → `TAP_STEP`. (정상 충전은 상승, ESR 삽입·해제 계단은 약 0.1V)
5. **남는 위험:** 분압 상단 저항만 고저항으로 열화하는 등 서서히 낮게 읽히는 고장은 검출 못 한다 → 독립 하드웨어 과전압 차단 필요 (`known_limitations.md` #19).

## 3b. 온도센서 이상

| 판정 | 원인 | 처리 |
|---|---|---|
| `SATURATED_OR_OPEN` (raw ≥ 1020) | 약 25°C 이하 정상 **또는** NTC 단선 — 구별 불가 | 히터만 금지/정지. 충방전·ESR·LEAK 는 계속 (차단 근거 없음) → 단선 시 과열 보호는 **독립 하드웨어**가 담당해야 함 |
| `SHORT_OR_LOW` (raw ≤ 5) | NTC 단락 또는 TEMP_OUT 접지 | 구별 가능한 이상: 새 출력 거부(`TEMP_INVALID`), 출력 ON 중이면 TRIP `TEMP_SENSOR_FAULT` |
| `ADC_INVALID` (환산값 범위 밖) | 비정상 값 | 위와 동일 |

## 4. 측정 유효성

| 항목 | 판정 | 데이터 표현 |
|---|---|---|
| 셀 전압 | 누적 탭 차분, 음수 그대로(클램프 없음) | 의존 탭 포화/AREF/STALE → `-32768` |
| 탭 역전 | 50mV 허용오차 | `voltageQuality` bit1 |
| 빈 팩 / 미연결 | 팩 < 50mV | bit4 경고 — **구분 불가**, ARM 은 허용(빈 팩 충전 시나리오) → 사람이 Stage 3 에서 확인 |
| NTC | raw ≥ 1020 → `SATURATED_OR_OPEN`, ≤ 5 → `SHORT_OR_LOW` | 온도 `-32768`; **절대 25.00°C 로 기록하지 않음** |

## 5. 경계값 시험 (자동, `tests/host/test_main.cpp`)

| 시험 | 확인 내용 |
|---|---|
| `charge_sequence_and_normal_stop` | 4.82V 에서 PACK_LIMIT, 릴레이 지연 개방, 재충전 LIMIT 거절 |
| `charge_cell_limit` | 1.61V 셀에서 CELL_LIMIT, trip 없음 |
| `pack_overvoltage_trips_and_latches` | 5.06V 에서 PACK_OV 래치, RESET 차단 → 정상화 후 RESET → READY(비ARM) |
| `cell_overvoltage_trips_even_when_idle` | 1.71V 셀 → CELL_OV (READY 에서도) |
| `saturated_tap_trips` | 5.4V 탭 포화 → ADC_SATURATED |
| `discharge_undervoltage_stop` | 0.34V 셀 → 방전 정지, 재시작 LIMIT |
| `charge_discharge_mutual_exclusion_and_deadtime` | CONFLICT, DEADTIME(200ms), 이후 허용 |
| `heartbeat_timeout_and_refresh_rules` | PING 유지, ERR/중복은 갱신 안 함, 5s 후 trip |
| `fault_injection_esr_leak_heat` | 595 비트, 동시성, TEMP_INVALID, 52°C 소프트 정지 |
| `heater_stops_when_ntc_becomes_unreadable` | 가열 중 NTC open → 정지 |
| `over_temperature_trip_only_for_valid_readings` | 포화는 고온 아님, 61°C trip, 46°C RESET 차단, 40°C 허용 |
| `aref_failure_locks_or_trips` | READY→LOCKED, ARMED→TRIP |
| `tap_inversion_while_armed_trips` | 음수 셀 → TRIP |
| `charge_requires_harness_map_verification` | 하네스 미검증 → 충전 포함 전 출력 잠금 |
| `charge_with_disconnected_harness_trips_no_response` / `empty_pack_that_responds_keeps_charging` | 전 탭 0V 충전 → 3s 후 TRIP / 실제 빈 팩은 계속 |
| `top_harness_unplugged_refuses_charge` / `harness_lost_while_charging_trips` / `normal_charge_ramp_is_not_a_step` | 부분 이탈 거부, 충전 중 이탈 TRIP, 정상 상승·ESR 계단은 오검출 없음 |
| `ntc_short_blocks_and_trips_actuators` / `ntc_out_of_range_during_discharge_trips` | NTC 단락 → 거부/TRIP, 포화는 충전 유지 |
| `watchdog_reset_boots_tripped` / `stalled_loop_trips_when_armed` | 리셋/루프 정지 처리 |
| `post_reports_pass_or_warnings_at_boot` / `post_fail_locks_until_selftest_passes` | 부팅 자체점검 결과 이벤트, 실패 래치 → SELFTEST 통과 후 ARM |
| `post_detects_reference_inversion_and_unstable_adc` / `post_rejects_implausible_calibration` | AREF·탭 역전·raw 흔들림·교정값 실패, 0V 팩은 경고 |
| `selftest_command_rules` / `watchdog_boot_reports_reset_cause_in_post` | SELFTEST 허용 상태, 리셋 원인 보고 |

## 6. 현재 회로가 해결하지 못하는 안전 위험 (요약 — 상세는 `known_limitations.md`)

1. **NTC 저온 포화 = 단선**: 히터 과열과 충전 중 셀 과열을 펌웨어가 확실히 감지할 수 없다 → HEAT 는 기본 잠금, 단선은 충전 차단 근거가 되지 못함, 별도 독립 과열 차단이 필수.
2. **부팅 전·부트로더 구간**: 핀은 외부 풀업/풀다운 저항에만 의존. 595 는 리셋 핀이 없어 /OE 풀업에 의존.
3. **릴레이 접점·MOSFET 상태 피드백 없음**: 명령과 실제가 달라도 펌웨어는 모른다. MOSFET 단락 고장 시 소프트웨어 보호 무력.
4. **팩 전류 미측정(Nano)**: 과전류 보호는 R17/R21·퓨즈·전원 장치에만 의존.
5. **ADC 단일 경로**: 분압 저항 개방 시 탭이 0V 로 읽혀 과전압을 저전압으로 오인할 수 있다 (탭 역전 검사가 일부만 포착).
6. **+5V_Cell 이 NTC 풀업과 충전 전원을 겸함**: 레일 변동이 온도 환산 오차가 된다 (V5 는 교정 상수).
