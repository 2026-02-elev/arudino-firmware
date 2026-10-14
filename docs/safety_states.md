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
        └─ SELF_TEST : 5Hz 샘플 2회 (AREF 밴드갭, 탭, NTC)
            ├─ 워치독 리셋 플래그 → TRIPPED(WATCHDOG_RESET)
            ├─ 브라운아웃(전원투입 아님) → TRIPPED(BROWNOUT_RESET)
            └─ LOCKED  : 측정 오류 또는 모든 게이트 잠김(기본 빌드) — 구동 명령 거부, 텔레메트리는 동작
               READY   : 측정 유효 + 최소 1개 게이트 해제(또는 벤치 빌드), 출력 OFF
                 └─ ARM (SYNC 이후) ─▶ ARMED : 출력 OFF, 하트비트 감시 시작
                      └─ CHARGE/DISCHARGE/ESR/LEAK/HEAT ─▶ ACTIVE
                           ├─ 정상 한계(4.80V/1.60V/0.35V/52°C/최대시간) → 해당 출력 OFF, ARMED 유지, 자동 재개 없음
                           ├─ OFF / SYNC → 모든 출력 OFF, READY
                           └─ 이상 → TRIPPED
TRIPPED : 모든 출력 OFF + 원인 코드 래치. 조건 정상 + 명시적 RESET → READY/LOCKED (ARM 아님)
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
| CHARGE | ARMED, `POWER` 게이트(팩 릴레이+MOS+R17 검증), 측정 유효, 팩 < 4.80V, 셀 < 1.60V | DISCHARGE/BENCH 와 배타, 방향 전환 dead-time 200ms |
| DISCHARGE | ARMED, `POWER` 게이트, 측정 유효, 모든 셀 > 0.35V | CHARGE 와 배타, dead-time 200ms |
| 팩 릴레이 | CHARGE/DISCHARGE 시퀀서만 제어 | 릴레이 ON → 50ms 후 MOS ON / MOS OFF → 50ms 후 릴레이 OFF |
| ESR | ARMED, `MAP` + `ESR_RELAY` 게이트, 측정 유효 | 셀별 600s |
| LEAK | ARMED, `MAP` 게이트, 측정 유효 | 동시 최대 2셀, 셀별 1800s |
| HEAT | ARMED, `MAP` + `THERMAL_PROTECTION` 게이트, 측정 유효, 해당 셀 온도 VALID 이고 < 52°C | 동시 1셀, PWM ≤ 128, 300s, PWM 변경은 시간 연장 안 함 |
| BENCH | 벤치 빌드 전용, ARMED, 다른 출력 모두 OFF | 단일 채널, 5s 펄스 |

- 끄는 방향의 명령(`CHARGE,0`, `ESR,n,0`, `HEAT,n,0` …)은 게이트·상태와 무관하게 항상 수락.
- 출력 갱신 순서: 끄는 전력 출력 → 릴레이/595/히터 → 켜는 전력 출력. 매 상태 변경과 trip 시 595 를 다시 0 으로 쓴다.
- `charge/discharge/relay/esrMask/leakMask/heat` 보고값은 **명령값**이다. 물리 피드백 회로가 없으므로 "명령상 OPEN = 물리적 OPEN" 으로 취급하지 않는다.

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
| `watchdog_reset_boots_tripped` / `stalled_loop_trips_when_armed` | 리셋/루프 정지 처리 |

## 6. 현재 회로가 해결하지 못하는 안전 위험 (요약 — 상세는 `known_limitations.md`)

1. **NTC 저온 포화 = 단선**: 히터 과열을 펌웨어가 확실히 감지할 수 없다 → HEAT 는 기본 잠금, 별도 독립 과열 차단이 필수.
2. **부팅 전·부트로더 구간**: 핀은 외부 풀업/풀다운 저항에만 의존. 595 는 리셋 핀이 없어 /OE 풀업에 의존.
3. **릴레이 접점·MOSFET 상태 피드백 없음**: 명령과 실제가 달라도 펌웨어는 모른다. MOSFET 단락 고장 시 소프트웨어 보호 무력.
4. **팩 전류 미측정(Nano)**: 과전류 보호는 R17/R21·퓨즈·전원 장치에만 의존.
5. **ADC 단일 경로**: 분압 저항 개방 시 탭이 0V 로 읽혀 과전압을 저전압으로 오인할 수 있다 (탭 역전 검사가 일부만 포착).
6. **+5V_Cell 이 NTC 풀업과 충전 전원을 겸함**: 레일 변동이 온도 환산 오차가 된다 (V5 는 교정 상수).
