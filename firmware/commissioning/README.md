# 시운전(commissioning) 펌웨어 이력

작성: Yongho Ahn <nanhosoft@gmail.com>

실물 PCB1×4 + PCB2 장비의 첫 충전부터 목표값 충·방전까지 단계별로 만든 **시험용 Arduino Nano 펌웨어**다.
각 버전은 이전 버전을 수정하지 않고 별도 스케치 폴더로 만들었으므로 여기서도 버전마다 폴더를 따로 둔다
(전달된 zip 내용 그대로, 바이트 동일). 일반 운전용 펌웨어 `firmware/CellGuardNano`(0.2.0)와는 별개다.

| 버전 | 폴더 | 스케치 | 핵심 변경 | AVR 빌드 (Flash / RAM) | 동봉 검증 |
|---|---|---|---|---|---|
| 0.1.1-FIRST-CHARGE | `v0.1.1-FIRST-CHARGE/` | `CellGuardNano_FirstCharge` | 최초 저전압 충전: 부팅당 1회, Q3 최대 2.5 s, 팩 520/셀 220 mV 정지, 방전·히터·ESR·누설 잠금, REF3040 4.096 V | 20 554 B / 1 160 B | – |
| 0.1.2-FIRST-CHARGE-TRACE | `v0.1.2-FIRST-CHARGE-TRACE/` | `CellGuardNano_FirstCharge_Trace` | `$CGX`: 트립을 일으킨 ADC 샘플 기록 | 20 772 B / 1 160 B | – |
| 0.1.3-FIRST-CHARGE-QUIET | `v0.1.3-FIRST-CHARGE-QUIET/` | `CellGuardNano_FirstCharge_QuietPulse` | MOSFET 펄스 충전, 한계 판정은 MOSFET OFF 샘플로만 (0.1.2 의 부하 중 CELL_OV 오측정 대응) | 22 612 B / 1 179 B | 스모크 PASS |
| 0.1.4-STAGE2-QUIET-RAMP | `v0.1.4-STAGE2-QUIET-RAMP/` | `CellGuardNano_Stage2_QuietRamp` | 셀 ~0.2 V 까지 2단계 (셀 200 / 팩 740 mV 정지, 4.5 s) | 22 750 B / 1 187 B | 스모크 PASS |
| 0.1.5-RUNTIME-RAMP | `v0.1.5-RUNTIME-RAMP/` | `CellGuardNano_RuntimeRamp` | Pi 명령 `RAMP`/`DRAIN,<mV/셀>`, 누적 ON 시간 예산, `cellguard_cycle.py` | 25 028 B / 1 213 B | 스모크·Pi·PTY PASS |
| **0.1.6-LOAD-VERIFY** (현재 실물) | `v0.1.6-LOAD-VERIFY/` | `CellGuardNano_LoadVerify` | 부하 중 탭 역전 의심 → MOSFET 즉시 OFF, `$CGY`, 무부하 재검증 후 `LOAD_TAP_UNSTABLE` 중단 / 실제 역전 TRIP | 25 612 B / 1 214 B | 스모크·Pi·PTY PASS |

- 커밋 날짜(author date)는 각 zip 안 파일의 최종 수정 시각(zip 에 시간대 정보가 없어 UTC 로 기록)이다.
- 빌드: `arduino-cli compile -b arduino:avr:nano:cpu=atmega328 firmware/commissioning/v0.1.6-LOAD-VERIFY/CellGuardNano_LoadVerify`
  (arduino:avr 1.8.8, 2026-10-27 확인). 동봉 검증은 각 폴더의 `validation/` (C++ 스모크는 PC 용 가상 기기 시험이며 실물 검증이 아니다).
- 0.1.6 은 Pi 수집기(`2026-02-elev/data-collector`)가 지원한다: `cg-collect cycle`, `import-cycle-log` 등. 같은 소스가 그 저장소 `tests/fw016/` 에 있다.
- 이 펌웨어들은 시운전용이다. 정격(2.7 V/셀) 충전·무인 운전 용도가 아니며, 각 폴더 README 의 제한·주의사항을 따른다.
