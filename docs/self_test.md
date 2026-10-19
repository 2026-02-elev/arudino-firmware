# CellGuard 부팅 자체점검 (POST) 과 테스트 모드

작성: Yongho Ahn <nanhosoft@gmail.com>

전원을 켜거나 리셋하면 Nano 는 **출력을 모두 끈 상태로 자체점검을 끝내야** 구동 명령을 받을 수 있다.
Pi 쪽 수집기(`2026-02-elev/data-collector`)는 시작할 때 이 결과와 링크·센서·저장소를 다시 확인한다
(`cg-collect selftest`, `--boot-check`; 수집기 README "부팅 점검" 참고).

## 1. 동작

```text
BOOT  → SELF_TEST (5Hz 샘플 3회, 0/200/400 ms) → CGE SELF_TEST → READY / LOCKED / TRIPPED
READY/LOCKED --CGC SELFTEST--> SELF_TEST → CGE SELF_TEST → READY / LOCKED     (테스트 모드: 언제든 재점검)
```

- 점검 중(SELF_TEST)에는 ARM 이 `BAD_STATE` 로 거부된다. 텔레메트리(CGT/CGS)는 계속 나간다.
- **실패 비트(아래 표, 리셋 원인 제외)는 래치**된다: 상태는 `LOCKED`, CGS `lockMask` bit7 `SELF_TEST_FAILED`,
  ARM 은 `ERR,SELF_TEST_FAILED`. 원인을 고친 뒤 `SELFTEST` 가 통과하거나 Nano 가 다시 부팅해야 풀린다.
  (센서가 저절로 정상값으로 돌아와도 풀리지 않는다 — 접촉 불량을 "가끔 정상"으로 넘기지 않기 위해.)
- 경고 비트는 막지 않는다. 기록·표시용이다.
- `SELFTEST` 는 SYNC 이후, READY/LOCKED 에서 모든 출력이 꺼져 있을 때만 수락한다 (ARMED/ACTIVE → `BAD_STATE`,
  TRIPPED → `TRIPPED`: trip 래치는 RESET 으로만 푼다). 부팅 점검이 진행 중이면 `OK,PENDING` — 그 결과를 기다리면 된다.

## 2. 결과 이벤트

```
CGE,eventSeq,millis,SELF_TEST,0,<실패 비트>,<경고 비트>,PASS|WARN|FAIL
```

| 실패 비트 | 이름 | 판정 | 의미 / 점검할 곳 |
|---|---|---|---|
| 1 | `AREF` | 밴드갭 raw 가 380..540 밖 (샘플 하나라도) | REF3025 2.5V, AREF 배선 |
| 2 | `ADC_SATURATED` | 탭 raw ≥ 1020 | 과전압 또는 47k/43k 분압기 이상 |
| 4 | `TAP_INVERSION` | 누적 탭이 50 mV 넘게 역전 | 8핀 하네스 순서·탭 개방 |
| 8 | `ADC_UNSTABLE` | 탭/밴드갭 raw 의 최대−최소 > 10 LSB (정지 상태 3샘플) | 접촉 불량, 기준전압 잡음 |
| 16 | `NTC_FAULT` | AREF 정상인데 NTC 단락(raw ≤ 5) 또는 변환 불가 | NTC·배선 단락 |
| 32 | `CALIBRATION` | 교정 상수가 허용범위 밖 (AREF 2.4–2.6V, 5V 4.5–5.5V, 이득 ±10%, 오프셋 ±200 mV, B 2500–5000, R25/풀업 1k–60k) | `calibration.h` 입력 오류 |
| 64 | `RESET_CAUSE` | 워치독/브라운아웃 리셋 후 부팅 | 이 비트는 잠금이 아니라 기존대로 TRIPPED(`WATCHDOG_RESET`/`BROWNOUT_RESET`) |

| 경고 비트 | 이름 | 의미 |
|---|---|---|
| 1 | `PACK_NEAR_ZERO` | 팩 < 50 mV: 빈 팩과 하네스 미연결을 구분할 수 없음 — 계측기로 확인 |
| 2 | `NTC_SATURATED` | NTC 포화: 약 25°C 이하이거나 개방(구분 불가). 히터는 계속 차단 |
| 4 | `CAL_NOMINAL` | 실측 교정이 아닌 공칭 상수 사용 중 |
| 8 | `HW_LOCKED` | 검증된 하드웨어 게이트가 없음 (기본 빌드: 모든 구동 명령 거부) |
| 16 | `SIM_OR_BENCH` | 호스트 시뮬레이터 또는 벤치 빌드 |

예: 기본 빌드를 실온에서 켜면 `SELF_TEST,0,0,14,WARN` (NTC 포화 + 공칭 교정 + 게이트 잠김), 호스트 시뮬레이터는 `30`.

## 3. 점검하지 못하는 것 (정직한 한계)

- **출력 경로(595 → ULN2803 → 릴레이/MOSFET/PC817/히터)는 되읽기 회로가 없어 확인할 수 없다.** 부팅 시 안전 레벨로
  내리는 것만 보장한다. 출력 확인은 벤치 빌드(`CG_BENCH_BUILD=1`, `BENCH` 명령)와 계측기로 사람이 한다
  (`calibration_and_bench_checklist.md`).
- 0 V 탭과 빈 셀, 포화 NTC 와 개방 NTC 는 회로상 구분할 수 없다 → 경고로만 남는다.
- 충전 중 하네스 이탈은 자체점검이 아니라 운전 중 보호(`CHARGE_NO_RESPONSE`, `TAP_STEP`)가 맡는다.
- 팩 전류(INA219)는 Pi 가 읽으므로 Pi 쪽 부팅 점검에서 확인한다.

## 4. 시험

- `tests/host/test_main.cpp`: `post_*`, `selftest_command_rules`, `watchdog_boot_reports_reset_cause_in_post`
- `tests/fixtures/09_self_test.transcript`: 실패 → 래치 → 수리 → SELFTEST 통과 → ARM 흐름 (UART 원문)
