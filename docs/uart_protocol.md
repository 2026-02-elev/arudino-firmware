# CellGuard Nano ↔ Pi UART 프로토콜 v1.0

- 문서 ID: CG-UART-1.0 (펌웨어 `0.2.0`, `PROTOCOL_VERSION = "1.0"`). 0.2.0 에서 하위호환 추가: `SELFTEST` 명령, `CGE SELF_TEST`, CGS lockMask bit7, ACK `SELF_TEST_FAILED` (프레임 필드 수 변경 없음)
- 작성/구현: Yongho Ahn <nanhosoft@gmail.com>
- 근거: `CellGuard_신규에이전트용_독립_펌웨어_전체명세서_20261014.md` §11 (이 문서는 그 명세의 **구체화**이며, 이전 펌웨어 버전과의 호환을 목표로 하지 않는다)
- 기준 구현: `firmware/CellGuardNano/cg_protocol.*`, `cg_controller.*`. Pi 측 구현은 별도 저장소 `2026-02-elev/data-collector` (`cg_collector/protocol.py`)

> **ACK(`CGA,…,OK`)는 "명령을 수락했다"는 뜻일 뿐, 물리적 출력·접점·전류가 실제로 바뀌었다는 증거가 아니다.**
> CGT/CGS/CGE의 `charge`, `discharge`, `relay`, `esrMask`, `leakMask`, `heat*` 값은 모두 **Nano가 명령한 GPIO 상태**이며,
> 릴레이 접점·MOSFET 도통·셀 전류의 실측이 아니다. Nano에는 팩 전류 센서가 없다(전류는 Pi의 INA219가 별도로 읽는다).

---

## 1. 물리 계층

| 항목 | 값 |
|---|---|
| 속도/형식 | 115200 baud, 8N1, 흐름제어 없음 |
| Pi → Nano | Pi `GPIO14/TXD` (헤더 8번, 3.3V) → Nano `D0/RX` (`U4_1.2`) |
| Nano → Pi | Nano `D1/TX` (`U4_1.1`, 5V) → R15 1kΩ / R16 2kΩ 분압(이론 3.33V) → Pi `GPIO15/RXD` (헤더 10번) |
| 공유 주의 | D0/D1은 USB-시리얼(업로드/디버그)과 공유된다. 업로드 중에는 Pi 쪽 UART를 분리하거나 Pi 송신을 멈춘다. |

## 2. 프레임

```
$<PAYLOAD>*<CRC16_HEX_4>\n        ("\r\n" 도 허용)
```

- `PAYLOAD`: 인쇄 가능한 ASCII `0x20..0x7E` 중 `$`, `*` 를 제외한 문자. 필드 구분자는 `,`. 공백을 넣지 않는다.
- CRC: **CRC-16/CCITT-FALSE** (poly `0x1021`, init `0xFFFF`, refin/refout 없음, xorout `0x0000`).
  계산 대상은 `$` 와 `*` **사이의 PAYLOAD 바이트만**이다. 대문자 16진수 4자리.
  - 기준 벡터: `"123456789"` → `29B1`
  - 예: `$CGC,1,PING*xxxx` 의 CRC 는 `"CGC,1,PING"` 에 대해 계산.
- **최대 프레임 길이: 192 바이트** (`$` 부터 줄끝 `\n` 까지, `\r` 포함). 따라서 PAYLOAD 최대 184 바이트.
  - Nano 수신: 192 바이트를 넘는 줄은 줄 끝(`\n`)까지 버리고 `rxOverflow` 카운터를 증가시킨다.
  - Nano 송신: 모든 송신 프레임은 192 바이트 이하임을 호스트 단위시험(`test_protocol_lengths`)으로 검증한다.
- `$` 이전의 바이트는 무시(노이즈). 프레임 중간에 `$` 가 다시 오면 이전 부분 프레임은 버리고(`rxFormatErr`++) 새로 시작한다.
- CRC 불일치 프레임은 **응답하지 않는다** (seq 를 신뢰할 수 없기 때문). `rxCrcErr`만 증가.
- 정수는 10진수. 부호가 허용된 필드만 `-` 사용. 선행 `+`, 선행 공백, 빈 필드는 형식 오류.

## 3. Pi → Nano 명령 `CGC`

```
CGC,<seq>,<CMD>[,<arg>...]
```

| CMD | 인자 | 동작 | 상태 요구 |
|---|---|---|---|
| `SYNC` | – | **모든 출력 즉시 OFF**, ARM 파기(ARMED/ACTIVE→READY, TRIPPED는 유지), seq 기준을 이 seq 로 재설정, 중복 캐시 삭제. 응답 `CGA` + `CGV` | 항상 |
| `PING` | – | 생존 확인. 응답 `CGA` | 항상 |
| `STATUS` | – | 응답 `CGA` + `CGS` | 항상 |
| `RAW` | – | 응답 `CGA` + `CGD` (가장 최근 5Hz 샘플의 평균 raw) | 항상 |
| `CAL` | – | 응답 `CGA` + `CGK` (교정 상수와 출처) | 항상 |
| `ARM` | – | READY→ARMED. **액추에이터를 켜지 않는다** | SYNC 이후, READY, 측정 유효 |
| `OFF` | – | 모든 출력 OFF. ARMED/ACTIVE→READY. TRIPPED 는 유지. **항상 성공(멱등)** | 항상 |
| `TRIP` | – | 모든 출력 OFF + `TRIPPED(HOST_TRIP)` 래치. **항상 성공(멱등)** | 항상 |
| `RESET` | – | TRIPPED 래치 해제 → READY/LOCKED. ARM 이 아님 | 해제 조건(§6) 충족 |
| `SELFTEST` | – | 자체점검(POST) 재실행: SELF_TEST 상태로 5Hz 샘플 3회 → `CGE SELF_TEST` 결과 → READY/LOCKED. 응답 `OK,PENDING`. 부팅 점검이 진행 중이면 그 결과를 기다리라는 뜻으로 `OK,PENDING` (`docs/self_test.md`) | SYNC 이후, READY/LOCKED, 모든 출력 OFF (ARMED/ACTIVE → `BAD_STATE`, TRIPPED → `TRIPPED`) |
| `CHARGE` | `0\|1` | 충전 경로 시작/정지 | ARMED/ACTIVE, 전력 게이트 해제 |
| `DISCHARGE` | `0\|1` | 방전 경로 시작/정지 | ARMED/ACTIVE, 전력 게이트 해제 |
| `ESR` | `cell_id(1..4),0\|1` | 셀 ESR 릴레이(RLY1) 코일 | ARMED/ACTIVE, 매핑+ESR 접점 게이트 |
| `LEAK` | `cell_id(1..4),0\|1` | 셀 PC817 누설 경로 | ARMED/ACTIVE, 매핑 게이트 |
| `HEAT` | `cell_id(1..4),pwm(0..255)` | 셀 히터 PWM. `0` = 정지 | ARMED/ACTIVE, 매핑+독립 열보호 게이트, 해당 셀 온도 `VALID` |
| `BENCH` | `channel(0..14),0\|1` | **벤치 빌드(`CG_BENCH_BUILD=1`) 전용** 단일 출력 시험. 일반 빌드에서는 `ERR,UNKNOWN_CMD` | ARMED, 셀/부하 분리 전제 |

`STOP` 의미의 `0` 인자(`CHARGE,0`, `ESR,n,0`, `HEAT,n,0` 등)는 출력을 끄는 방향이므로 **게이트/상태와 무관하게 수락**된다(이미 꺼져 있으면 `OK,ALREADY`).

### 3.1 시퀀스 규칙

- seq 범위 `0..65535`, 65535 다음은 0 (wrap).
- 부팅 후 첫 `SYNC` 이전에는 `SYNC/PING/STATUS/RAW/CAL/OFF/TRIP` 만 실행되고 나머지는 `ERR,NOSYNC`. 이 구간에서는 중복 판정을 하지 않는다.
- `SYNC` 는 seq 와 무관하게 항상 수락되며 `lastSeq = seq` 로 재설정한다. **seq 기준 재설정은 SYNC 에서만** 일어난다.
- SYNC 이후 명령 seq `s` 에 대해 `d = (s - lastSeq) mod 65536`:
  - `d == 0` → **중복**: 실행하지 않고 직전 `CGA` 를 **바이트 단위로 동일하게** 재전송 (부속 `CGS/CGD/CGK` 는 재전송하지 않음). 단 `OFF/TRIP` 의 중복은 멱등이므로 다시 실행한 뒤 캐시 응답을 보낸다.
  - `1 ≤ d ≤ 32767` → **새 명령**: 실행, `lastSeq = s`. `d > 1` 이면 `seqGap` 진단 카운터 증가(거절하지 않음).
  - `d ≥ 32768` → **오래된 명령**: `ERR,OLDSEQ`, 실행하지 않음. 예외: `OFF`/`TRIP` 은 안전 우선으로 **실행**하고 `OK,OLDSEQ` 로 응답(`lastSeq` 는 바뀌지 않음).
- 하트비트(§7)는 **새로 실행되어 `OK` 로 끝난 명령**만 갱신한다. `ERR` 응답, 중복 재전송, CRC 오류는 갱신하지 않는다.

## 4. Nano → Pi 프레임

### 4.1 `CGA` — 명령 응답 (4 필드)

```
CGA,<seq>,OK,<detail>
CGA,<seq>,ERR,<reason>
```

- `seq`: 응답 대상 명령의 seq. seq 를 해석할 수 없는 형식 오류는 `-1`.
- `detail`: `NONE` | `ALREADY`(이미 해당 상태) | `OLDSEQ`(OFF/TRIP 을 오래된 seq 로 실행) | `NOT_TRIPPED`(RESET 시 래치 없음) | `PENDING`(릴레이 안착 후 출력 예정)
- `reason`:

| reason | 의미 |
|---|---|
| `BAD_FORMAT` | 필드 수/문자/정수 형식 오류 |
| `BAD_ARGS` | 인자 범위 오류 (cell_id, 0/1, pwm 범위 등) |
| `UNKNOWN_CMD` | 정의되지 않은 명령 |
| `NOSYNC` | SYNC 전 실행 불가 명령 |
| `OLDSEQ` | 오래된 seq |
| `NOT_ARMED` | ARMED/ACTIVE 가 아님 |
| `TRIPPED` | TRIPPED 래치 상태 |
| `BAD_STATE` | 현재 상태에서 불가 (예: 이미 ARMED 인데 ARM 이 아닌 상태 오류) |
| `HARDWARE_LOCKED` | 실물 검증 게이트 미해제 (매핑/릴레이 접점/MOS/R17/열보호) |
| `MEAS_INVALID` | 측정 품질 불량(포화·탭역전·AREF·stale) |
| `CONFLICT` | 충전/방전 동시 요청 |
| `DEADTIME` | 반대 방향 정지 후 dead-time 미경과 |
| `LIMIT` | 이미 정지/보호 임계 도달 (예: 팩 ≥4.80V 에서 CHARGE) |
| `CONCURRENCY` | 동시 고장 주입 수 / PWM 상한 초과 |
| `TEMP_INVALID` | HEAT: 해당 셀 온도 품질이 VALID 아님 (NTC 포화/단선 구분 불가). CHARGE/DISCHARGE/ESR/LEAK/HEAT: 임의 셀에 구별 가능한 NTC 이상(`SHORT_OR_LOW`/`ADC_INVALID`) |
| `RESET_BLOCKED` | RESET 해제 조건 미충족 |
| `SELF_TEST_FAILED` | 자체점검 실패가 래치된 상태에서 ARM (SELFTEST 통과 또는 재부팅 전까지) |

### 4.2 `CGT` — 1Hz 텔레메트리 (23 필드, 고정)

```
CGT,seq,millis,v1_mV,v2_mV,v3_mV,v4_mV,t1_cC,t2_cC,t3_cC,t4_cC,charge,discharge,armed,esrMask,leakMask,heat1,heat2,heat3,heat4,trip,voltageQuality,tempQualityMask
```

| # | 필드 | 형식 | 의미 |
|---:|---|---|---|
| 0 | `CGT` | | |
| 1 | `seq` | 0..65535 | 텔레메트리 seq (명령 seq 와 별개, wrap). 같은 주기의 `CGS` 와 공유 |
| 2 | `millis` | uint32 | 해당 5Hz 샘플 취득 시각 (MCU 상대시간) |
| 3–6 | `v1_mV..v4_mV` | int | **논리 셀 1..4** 전압 = 누적 탭 차분. 음수 허용(탭 역전 시 클램프하지 않음). 무효 = `-32768` |
| 7–10 | `t1_cC..t4_cC` | int | 논리 셀 1..4 NTC 온도 ×100. **품질이 VALID 일 때만** 값, 아니면 `-32768` |
| 11 | `charge` | 0/1 | 충전 MOS(Q3, D9 LOW) **명령** 상태 |
| 12 | `discharge` | 0/1 | 방전 MOS(Q4, D10 HIGH) **명령** 상태 |
| 13 | `armed` | 0/1 | 상태가 ARMED 또는 ACTIVE |
| 14 | `esrMask` | 0..15 | **논리 셀 마스크** (bit0 = cell1). HC595 물리 비트 아님 |
| 15 | `leakMask` | 0..15 | 논리 셀 마스크 (bit0 = cell1) |
| 16–19 | `heat1..heat4` | 0..255 | 논리 셀 1..4 히터 PWM 명령값 |
| 20 | `trip` | 0..255 | 래치된 trip code (§6.2), 없으면 0 |
| 21 | `voltageQuality` | 비트마스크 | §5.1 |
| 22 | `tempQualityMask` | 0..255 | 셀당 2비트 (§5.2) |

- 셀 무효(`-32768`) 규칙: 셀 i 가 의존하는 탭(`tap[i]`, `tap[i-1]`) 중 하나라도 ADC 포화이거나, AREF_INVALID/STALE 이면 무효. 탭 역전은 **값을 그대로(음수 가능) 보고**하고 품질 비트로 표시한다.

### 4.3 `CGS` — 보조 상태 (17 필드, 1Hz `CGT` 직후 + `STATUS` 응답)

```
CGS,seq,millis,state,trip,relay,lockMask,hbAge_ms,lastCmdSeq,rxOk,rxCrcErr,rxFormatErr,rxOverflow,resetFlags,loopOverruns,freeRam,bandgapRaw
```

| # | 필드 | 의미 |
|---:|---|---|
| 1 | `seq` | 동반한 CGT 의 seq (STATUS 응답일 때는 마지막으로 보낸 CGT seq) |
| 2 | `millis` | 송신 시각 |
| 3 | `state` | `BOOT_SAFE`/`SELF_TEST`/`LOCKED`/`READY`/`ARMED`/`ACTIVE`/`TRIPPED` |
| 4 | `trip` | trip code |
| 5 | `relay` | 팩 릴레이(RLY2, D8) 코일 **명령** 0/1. 접점 상태 아님 |
| 6 | `lockMask` | bit0 `POWER_LOCKED`, bit1 `ESR_LOCKED`, bit2 `LEAK_LOCKED`, bit3 `HEAT_LOCKED`, bit4 `MEAS_INVALID`, bit5 `NOSYNC`, bit6 `TEMP_SENSOR_FAULT` (유효 샘플에서 NTC 단락/범위 밖), bit7 `SELF_TEST_FAILED` (자체점검 실패 래치) |
| 7 | `hbAge_ms` | 마지막 유효 하트비트 이후 경과(ms, 최대 999999). 없으면 999999 |
| 8 | `lastCmdSeq` | 마지막 실행 seq, 없으면 -1 |
| 9–12 | `rxOk,rxCrcErr,rxFormatErr,rxOverflow` | 수신 카운터 (uint16 wrap) |
| 13 | `resetFlags` | 부팅 시 MCUSR: bit0 PORF, bit1 EXTRF, bit2 BORF, bit3 WDRF |
| 14 | `loopOverruns` | 5Hz 샘플 주기 지연 횟수 |
| 15 | `freeRam` | 스택–힙 간 여유 바이트 (호스트 빌드는 0) |
| 16 | `bandgapRaw` | 내부 1.1V 밴드갭을 외부 AREF 로 변환한 raw (AREF 건전성 지표, 이론 ≈450) |

### 4.4 `CGD` — RAW 응답 (10 필드)

```
CGD,seq,rawA0,rawA1,rawA2,rawA3,rawA4,rawA5,rawA6,rawA7
```

- `seq` = RAW 명령 seq. 값은 가장 최근 5Hz 샘플에서 채널별 4회 평균(반올림) raw `0..1023`.
- **A0..A3 = 누적 탭 (cell1, cell1+2, cell1+2+3, pack)**, **A4..A7 = NTC (cell1..cell4)** — Arduino 아날로그 채널 순서 그대로이며 셀 매핑 표(§8)와 일치.

### 4.5 `CGE` — 이벤트 (8 필드)

```
CGE,eventSeq,millis,eventCode,cell_id,requested,commanded,reason
```

- `eventSeq` 0..65535 wrap (명령/텔레메트리 seq 와 별개). `millis` = **출력이 실제로 바뀐(명령된) 시각**. 명령 수신 시각은 `CGA` 수신 시각으로 Pi 가 기록한다.
- `cell_id`: 0 = 팩/시스템, 1..4 = 논리 셀.
- `requested`: 호스트가 요청한 값, `commanded`: Nano 가 실제로 출력에 명령한 값.

| eventCode | requested / commanded | reason 예 |
|---|---|---|
| `BOOT` | 0/0 | `POWER_ON` `EXTERNAL` `BROWNOUT` `WATCHDOG` `UNKNOWN` |
| `SYNC` | seq 하위 15비트 / 0 | `HOST` |
| `ARM` / `DISARM` | 1/1, 0/0 | `HOST`, `OFF`, `SYNC` |
| `STATE` | 이전 상태 번호 / 새 상태 번호 | 상태 이름 (새 상태) |
| `TRIP` | 0/0 | trip 이름 (§6.2) |
| `RESET` | 1/1 | `HOST` |
| `SELF_TEST` | 실패 비트 / 경고 비트 | `PASS` `WARN` `FAIL` — 비트 정의는 `docs/self_test.md` |
| `RELAY_ON` / `RELAY_OFF` | 1/1, x/0 | `HOST` `SEQUENCER` `TRIP` |
| `CHARGE_START` / `CHARGE_STOP` | 1/1, x/0 | `HOST` `PACK_LIMIT` `CELL_LIMIT` `TIMEOUT` `TRIP` `OFF` `SYNC` |
| `DISCHARGE_START` / `DISCHARGE_STOP` | 1/1, x/0 | `HOST` `CELL_UNDERVOLTAGE` `TIMEOUT` `TRIP` `OFF` `SYNC` |
| `ESR_START` / `ESR_STOP` | 1/1, x/0 | `HOST` `TIMEOUT` `TRIP` `OFF` `SYNC` |
| `LEAK_START` / `LEAK_STOP` | 1/1, x/0 | 동일 |
| `HEAT_START` / `HEAT_SET` / `HEAT_STOP` | pwm/pwm, x/0 | `HOST` `TIMEOUT` `TEMP_SOFT_LIMIT` `TEMP_INVALID` `TRIP` `OFF` `SYNC` |
| `BENCH_ON` / `BENCH_OFF` | 채널/1, 채널/0 | `HOST` `TIMEOUT` `TRIP` |

### 4.6 `CGV` — 버전/검증 플래그 (5 필드, 부팅 시 + `SYNC` 응답)

```
CGV,firmware_version,protocol_version,map_ver,flags
```

- 예: `CGV,0.2.0,1.0,PCB2-20260918-R2,0`
- `flags` (10진 정수 비트마스크). **모두 사람이 실물 검증 후 `hardware_verification.h` 에 기록해야만 1 이 된다.**

| bit | 이름 | 기본 |
|---:|---|---:|
| 0 | `MAP_VERIFIED` (셀 2핀↔8핀 하네스 매핑) | 0 |
| 1 | `THERMAL_PROTECTION_VERIFIED` (독립 과열 차단) | 0 |
| 2 | `CURRENT_SENSOR_DECLARED` (외부 INA219 + H4 직렬 경로 설치 선언. Nano 는 전류를 읽지 않음) | 0 |
| 3 | `PACK_RELAY_VERIFIED` (RLY2 COM/NO/NC 실측) | 0 |
| 4 | `ESR_RELAY_VERIFIED` (RLY1 접점 실측) | 0 |
| 5 | `POWER_MOS_VERIFIED` (Q2/Q3/Q4 핀배열·극성 실측) | 0 |
| 6 | `R17_VERIFIED` (R17 실장값 실측) | 0 |
| 7 | `NTC_HW_REVISED` (NTC 2.5V 분압 하드웨어 개조) | 0 |
| 8 | `BENCH_BUILD` | 0 |
| 9 | `HOST_SIM_BUILD` (PC 호스트 시뮬레이터 빌드 — **실측 데이터 아님**) | 0 |
| 10 | `POWER_UNLOCKED` (파생: 충방전 게이트 해제) | 0 |
| 11 | `ESR_UNLOCKED` (파생) | 0 |
| 12 | `LEAK_UNLOCKED` (파생) | 0 |
| 13 | `HEAT_UNLOCKED` (파생) | 0 |

### 4.7 `CGK` — 교정 정보 (`CAL` 응답, 16 필드)

```
CGK,seq,calSource,calId,aref_mV,v5_mV,gain0_ppm,gain1_ppm,gain2_ppm,gain3_ppm,off0_mV,off1_mV,off2_mV,off3_mV,ntcB_K,ntcR25_ohm
```

- `calSource`: `NOMINAL` (기본 공칭값, 실측 아님) 또는 `MEASURED` (사람이 측정해 `calibration.h` 에 기록).
- `gainN_ppm`: 탭 채널 이득 보정(1000000 = 1.0). `offN_mV`: 탭 채널 오프셋.

## 5. 품질 코드

### 5.1 `voltageQuality` 비트

| bit | 이름 | 조건 | 오류 여부 |
|---:|---|---|---|
| 0 | `ADC_SATURATED` | A0..A3 중 하나라도 raw ≥ 1020 | 오류 |
| 1 | `TAP_INVERSION` | `tap[i] < tap[i-1] − 50mV` | 오류 |
| 2 | `AREF_INVALID` | 밴드갭 raw 가 `[380, 540]` 밖 (AREF 미연결/이상) | 오류 |
| 3 | `STALE` | 유효 샘플 없음 또는 2 주기 이상 지연 | 오류 |
| 4 | `PACK_NEAR_ZERO` | 팩 탭 < 50mV — **빈 팩과 미연결을 구분할 수 없음** | 경고 |

정규화 레코드 `voltage_quality` 변환 우선순위: `AREF_INVALID` > `ADC_SATURATED` > `TAP_INVERSION` > `MISSING`(STALE) > `VALID`.

### 5.2 `tempQualityMask`

셀 n (1..4) 의 코드는 `(mask >> (2*(n-1))) & 3`:

| 코드 | 이름 | 조건 |
|---:|---|---|
| 0 | `VALID` | 5 < raw < 1020 이고 환산 온도가 −40..150°C |
| 1 | `SATURATED_OR_OPEN` | raw ≥ 1020 — **약 25°C 이하 정상 저온과 NTC 단선을 구분할 수 없음** |
| 2 | `SHORT_OR_LOW` | raw ≤ 5 — NTC 단락 또는 비정상 저전압 |
| 3 | `ADC_INVALID` | AREF_INVALID/STALE, 또는 환산값 범위 밖 |

## 6. 상태와 trip

### 6.1 상태 번호

| 번호 | 상태 |
|---:|---|
| 0 | `BOOT_SAFE` |
| 1 | `SELF_TEST` |
| 2 | `LOCKED` |
| 3 | `READY` |
| 4 | `ARMED` |
| 5 | `ACTIVE` |
| 6 | `TRIPPED` |

### 6.2 trip code

| code | 이름 | 조건 |
|---:|---|---|
| 0 | `NONE` | |
| 1 | `PACK_OV` | 팩 ≥ 5.05V |
| 2 | `CELL_OV` | 임의 셀 ≥ 1.70V |
| 3 | `OVER_TEMP` | VALID 온도 ≥ 60°C |
| 4 | `HEARTBEAT_TIMEOUT` | ARMED/ACTIVE 에서 5s 이상 유효 하트비트 없음 |
| 5 | `ADC_SATURATED` | ARMED/ACTIVE 중 탭 포화 |
| 6 | `TAP_INVERSION` | ARMED/ACTIVE 중 탭 역전 |
| 7 | `AREF_INVALID` | ARMED/ACTIVE 중 AREF 이상 |
| 8 | `HOST_TRIP` | `TRIP` 명령 |
| 9 | `WATCHDOG_RESET` | 워치독 리셋 후 부팅 |
| 10 | `BROWNOUT_RESET` | 브라운아웃 리셋 후 부팅 |
| 11 | `STALE_SAMPLE` | 샘플 루프 정지/지연 (ARMED/ACTIVE) |
| 12 | `INTERNAL` | 내부 불변식 위반 (예: 충방전 동시 명령 감지) |
| 13 | `CHARGE_NO_RESPONSE` | 팩 < 1.0V 에서 충전 시작 후 3s 안에 팩이 100mV 이상 오르지 않음 (8핀 하네스/탭 분압 개방 의심) |
| 14 | `TAP_STEP` | 충전 중 임의 탭이 한 샘플(200ms) 사이 300mV 넘게 하강 (하네스 이탈 의심) |
| 15 | `TEMP_SENSOR_FAULT` | 출력이 하나라도 켜진 동안 임의 셀 NTC 가 `SHORT_OR_LOW`/`ADC_INVALID` |

`RESET` 해제 조건: 측정 품질 오류 비트 없음, 팩 < 5.05V, 모든 셀 < 1.70V, VALID 온도는 모두 < 45°C.

## 7. 하트비트와 재연결

- ARMED/ACTIVE 에서 5000ms 동안 유효 하트비트(§3.1)가 없으면 `TRIPPED(HEARTBEAT_TIMEOUT)`.
- 권장 호스트 동작: ARMED 동안 1s 주기 `PING`. 응답 타임아웃 300ms, **같은 seq 로** 최대 3회 재전송.
- Pi 재시작/재연결 시: `SYNC` → (TRIPPED 면 원인 확인 후 `RESET`) → `ARM` → 개별 출력 명령. SYNC 자체가 모든 출력을 끈다.

## 8. 논리 셀 ↔ 채널 매핑 (가정, 하네스 미검증)

| cell | 2핀 | 8핀 | 탭 ADC | NTC ADC | 히터 | ESR 595 bit | LEAK 595 bit |
|---:|---|---|---|---|---|---:|---:|
| 1 | H5_1 | H_1 | A0 | A4 | D5 | 3 | 7 |
| 2 | H6_1 | H8_1 | A1 | A5 | D11 | 2 | 6 |
| 3 | H3_1 | H7_1 | A2 | A6 | D6 | 1 | 5 |
| 4 | H2_1 | H1_1 | A3 | A7 | D3 | 0 | 4 |

UART 의 `esrMask/leakMask` 는 위 **논리 셀 비트**이다. 물리 595 비트 변환은 펌웨어 내부(`pinmap.h`)에서만 일어난다.

## 9. 예시 (CRC 는 실제 계산값)

예시 프레임과 기대 응답은 `tests/fixtures/*.transcript` 의 골든 트랜스크립트에 있으며, `tests/host` 시뮬레이터로 검증한다. Pi 수집기(`data-collector`)는 같은 시뮬레이터에 대해 통합시험을 수행한다.
