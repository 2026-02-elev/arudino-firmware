# CellGuard 필수 미해결 목록 (Known limitations)

- 작성/구현: Yongho Ahn <nanhosoft@gmail.com>
- 상태 표기: **OPEN** = 미해결, 사람이 실물로 확인/조치해야 함. 펌웨어는 해당 기능을 잠근 채 출고한다.

> 이 목록을 문서화했다고 위험이 해결된 것이 아니다. 각 항목은 실물 검증 기록(`calibration_and_bench_checklist.md`)과
> `hardware_verification.h` 게이트 해제 기록이 있어야 닫힌다.

| # | 항목 | 증거 수준 | 현재 펌웨어 대응 | 닫는 조건 |
|---:|---|---|---|---|
| 1 | **셀 하네스 대응 및 탭 측정 경로** (2핀 H5/H6/H3/H2 ↔ 8핀 H_/H8/H7/H1_1, 47k/43k) | H — 넷리스트에 짝짓는 네트 없음 | `CG_HW_MAP_VERIFIED=0` → **충방전 포함** 모든 액추에이터 `HARDWARE_LOCKED`. 해제 후에도 `CHARGE_NO_RESPONSE`/`TAP_STEP`/탭 역전으로 이탈 감시 | 체크리스트 B-4, C-5, 셀별 표 서명 |
| 2 | **RLY2 COM/NO/NC** — 코일 ON 이 팩 연결인지 | H | `CG_HW_PACK_RELAY_VERIFIED=0` → CHARGE/DISCHARGE 잠금. NC 배선이면 빌드 `#error` | B-5 무전원 도통 + 제한전류 구동 |
| 3 | **RLY1 접점 (×4)** — 코일 ON 이 0.47Ω 삽입인지 | H | `CG_HW_ESR_RELAY_VERIFIED=0` → ESR 잠금 | B-5 |
| 4 | **NTC 저온 포화/단선 구분 불가** (2.5V AREF 직결, 추가 분압 없음) | N + X | 포화 = `SATURATED_OR_OPEN`, 온도 null. HEAT 는 VALID 온도에서만, 기본 잠금. 구별 가능한 단락/범위 밖은 출력 거부·`TEMP_SENSOR_FAULT` TRIP. **단선은 충전 차단 근거가 안 됨** | 독립 과열 차단 설치·시험 (`CG_HW_THERMAL_PROTECTION_VERIFIED`), 필요 시 NTC 분압 하드웨어 개정 + 별도 변환식 |
| 5 | **외부 INA219 미구매** — I²C(H9) + 션트 직렬(H4) 둘 다 필요 | N + X | Nano 는 전류를 읽지 않음. Pi 수집기(`data-collector`) 기본값은 미설치 → `pack_current_a=null`, `INA219_UNAVAILABLE` | 모듈 확보, 션트값·정격·설치 부호 실측 후 `cg-collect --ina219 --shunt-ohm … --current-sign …` |
| 6 | **R17 실장값** — 넷리스트 10Ω, 의도 22Ω 5W | N vs I | 펌웨어는 R17 값을 계산에 쓰지 않음. `CG_HW_R17_VERIFIED=0` → 충전 잠금 | B-6 저항 실측 |
| 7 | **MOSFET Q2/Q3/Q4 핀배열·극성** (SOT-23 풋프린트 1번) | I + H | `CG_HW_POWER_MOS_VERIFIED=0` → 충방전 잠금 | A-1, C-2 |
| 8 | **40핀 IDC 리본 1번 방향/도통** | H | – (펌웨어 범위 밖) | A-7 |
| 9 | **Nano USB 역급전** — USB 와 +5V_Cell 동시 연결 | H | – | A-8, USB 연결 시 12V 전원 분리 절차 |
| 10 | **퓨즈 FH1/FH2 정격·실장** | H | – | A-3 |
| 11 | **부팅 전 하드웨어 안전** — 리셋/부트로더 구간, 595 무리셋 | N + H | `.init3` 에서 최대한 빨리 안전 레벨, 595 는 0 래치 후 /OE enable | 체크리스트 D (오실로스코프 글리치 시험), 필요 시 ULN 입력 풀다운 추가 |
| 12 | **/OE=HIGH 시 ULN 입력 부유** | D + H | /OE 를 0 래치 후 LOW 로 유지 | D-3 |
| 13 | **MP1584 출력 5V 여부** (U5/U6 각각) | H | V5 는 교정 상수(공칭 5000mV) | C-1 |
| 14 | **커넥터 피치** — 풋프린트 XH 2.50mm vs 주문 PH 2.0 | N vs 주문 | – | A-4 |
| 15 | **슈퍼커패시터 극성/정격** (넷리스트 4.7F, 주문 5F 2.7V) | N vs 주문 | 운용 상한 1.60V/1.70V (정격 2.7V 아님) | A-5 |
| 16 | **Pi 3.3V → Nano RX 5V 입력 여유** (VIH 0.6Vcc=3.0V) | D | – | 오실로스코프/통신 오류율 확인 |
| 17 | **Optiboot 부트로더의 MCUSR 소거** | D | WDT 리셋 판정은 MCUSR 기준. Optiboot 가 플래그를 지우면 `resetFlags=0`(UNKNOWN) 으로 부팅 — 어떤 리셋이든 ARM 은 항상 해제되므로 재ARM 은 자동으로 일어나지 않음 | 구형 부트로더 사용 시 WDT 리셋 후 부트루프 가능성 점검(체크리스트 D-5) |
| 18 | **Serial RX 버퍼 64B** — 블로킹 송신 중 수신 손실 가능 | D | Pi 는 ACK 대기 후 다음 명령, 같은 seq 재전송 | 통신 오류 카운터(`CGS`) 모니터 |
| 19 | **분압 저항 개방/열화 시 낮게 오독** | X | 하네스 게이트 + 탭 역전 + `CHARGE_NO_RESPONSE` + `TAP_STEP` 로 급격한 이탈은 포착. 서서히 낮아지는 오독은 검출 불가 | 독립 하드웨어 과전압 차단 권장 |
| 20 | **MOSFET 단락 고장, MCU 정지** | X | 소프트웨어 보호 무력 | 독립 하드웨어 보호, 감독 운용 |
| 21 | **빈 팩과 미연결 구분 불가** (팩 < 50mV) | X | `PACK_NEAR_ZERO` 경고 비트 | Stage 3 에서 사람이 멀티미터로 확인 |

## 인증 단계 구분

| 단계 | 의미 | 현재 |
|---|---|---|
| `SOFTWARE_TESTED` | 컴파일 + 호스트 자동시험 통과 | **달성** (docs/acceptance_status.md) |
| `BENCH_VERIFIED` | 전원·센서·포트 실물 시험 | 미수행 |
| `SUPERVISED_CYCLE_VERIFIED` | 사람이 지켜본 충방전 | 미수행 |
| `UNATTENDED_APPROVED` | 독립 보호·위험 검토 후 별도 승인 | 미수행 — **이 펌웨어만으로는 불가** |
