# CellGuardNano_FirstCharge — 최초 저전압 충전 확인 전용

**완성 장비용 펌웨어가 아닙니다.** Arduino Nano용 1회성 시운전 버전입니다.
원본 `CellGuardNano`는 손대지 않았으며, 안전을 위해 이 버전과 구별해 보관하세요.

## 이 버전이 허용하는 것

- 전압·NTC를 200ms 간격으로 측정하고 1초마다 `$CGT`, `$CGS`를 출력합니다.
- 4.096V 외부 REF3040 기준 A0~A3 누적 전압을 계산합니다.
- 8핀 신호선/온도센서 경로가 유효하고 시작 전 4셀 모두 0V 부근일 때만 `ARM` 가능합니다.
- **`SYNC` → `ARM` → `CHARGE,1`** 순서로 명시적 명령을 받았을 때 **부팅당 단 한 차례** 충전합니다.
- RLY2를 먼저 켠 뒤 Q3을 켭니다. Q3은 최대 **2.5초** 뒤 자동으로 꺼지며, 이후 RLY2가 열립니다.
- 충전 목표 상한: 팩 **520mV**, 개별 셀 **220mV**. 그보다 높은 값은 비상 정지: 팩 **620mV**, 셀 **280mV**.
- 충전 중 예상 상승이 없거나, 각 셀에 충분한 상승이 없거나, ADC/NTC 오류가 있으면 즉시 중단합니다.
- 정지 후 자동 재시작하지 않습니다. 다시 부팅해도 팩 잔류전압이 100mV보다 높으면 충전 거절합니다.
- **방전(Q4), 히터, ESR 및 누설 주입은 전부 잠금**을 유지합니다.

이 제한은 외부 하드웨어 고장을 물리적으로 차단하는 별도 과전압 회로를 대신하지 않습니다. 시험 내내 사람이 옆에서 관찰하고, 이상 시 12V 전원을 즉시 차단하세요.

## 시작 전

1. **12V 전원 OFF**, Nano USB 분리.
2. 외부 테스트용 **22Ω/5W 저항 제거**. PCB2의 **내장 R17 22Ω**은 그대로 둡니다.
3. 4개 커패시터의 정격·극성 및 PCB1↔PCB2 2핀 전원선/8핀 신호선 1~4번 매칭이 올바른지 확인합니다.
4. Arduino IDE에서 `CellGuardNano_FirstCharge/CellGuardNano_FirstCharge.ino`를 열어 업로드합니다.
5. 업로드 후 Nano USB 분리, 네 개 셀 전원선을 전원 OFF 상태에서 연결합니다.
6. 12V 전원 인가 후 Raspberry Pi에서 `$CGS`가 `READY`이며 `$CGT`의 네 셀 전압이 정상적으로 0V 근처, 네 NTC 온도가 유효한지 확인합니다. `LOCKED` 또는 `TRIPPED`이면 진행하지 마세요.

## Pi에서 1회 충전 명령

**모든 부품을 올바르게 연결하고 사람이 계측기를 보면서 진행하는 경우에만 실행합니다.**

```bash
sudo stty -F /dev/serial0 115200 cs8 -parenb -cstopb raw -echo -ixon -ixoff -crtscts
sudo bash -c 'timeout 8 cat /dev/serial0 & sleep 1; printf "%s\n" "\$CGC,1,SYNC*5FC9" > /dev/serial0; sleep 0.25; printf "%s\n" "\$CGC,2,ARM*8B9A" > /dev/serial0; sleep 0.25; printf "%s\n" "\$CGC,3,CHARGE,1*B28A" > /dev/serial0; wait'
```

세 명령에는 CCITT-FALSE CRC가 포함되어 있습니다. 출력 중 `$CGA`의 결과와
`$CGE, ..., CHARGE_START` 및 `CHARGE_STOP`/`TRIP` 이벤트를 확인하세요.
충전 후의 `$CGT`에서 네 개 셀 전압이 양수로 증가하고 비슷한 범위인지 확인합니다.

시험이 끝나면 12V 전원을 OFF 하고 결과 로그를 검토하기 전까지 추가 충전하지 마세요.

## 한계

- PC의 `g++` 로 안전 상태 전이, 차단, 불량 NTC/AREF에 대한 로직 테스트는 수행했으나,
  이 환경에는 Arduino AVR 빌드 도구가 없어 실제 Nano용 바이너리 컴파일/업로드는 검증하지 못했습니다.
- 신호선 매칭과 실제 12V 회로의 독립 보호회로 상태는 소프트웨어로 증명할 수 없습니다.
- 단순한 펌웨어 제한만으로 부품 고장·MOSFET 단락을 감당할 수 없습니다.
