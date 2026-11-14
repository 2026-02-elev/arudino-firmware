# CellGuardNano Runtime 0.2.0 — 복합 고장 동시 재현

`CellGuardNano_Runtime` 0.1.9를 바탕으로 한다. OPERATE 프로파일(`CONF 4 1`)의 ESR/LEAK/HEAT를 **동시에** 켤 수 있게 바꿨다.
PTEST 프로브(TEST 프로파일)는 0.1.9와 같이 한 번에 하나만 돈다.

## 바뀐 점

| 항목 | 0.1.9 | 0.2.0 |
|---|---|---|
| ESR/LEAK/HEAT 동시 실행 | 하나만 (나머지는 `CONFLICT`) | 함께 켜진다. 같은 셀의 같은 기능을 두 번 켜면 `CONFLICT` |
| 기능별 셀 수 한도 | - | ESR 2, LEAK 2, HEAT 1 (`MAX_*_CELLS`, 넘으면 `LIMIT`) |
| 끄기 | `OFF`만 | `ESR/LEAK/HEAT n 0`으로 하나씩 끈다. `OFF`는 전부 끈다 |
| 시간 제한 | 프로브 하나 기준 | 기능마다 따로 (`esr_s`, `leak_s`, `heat_s`). 끝나면 `*_STOP,TIMEOUT` |
| 고장 중 DRAIN | ESR일 때만 | ESR/LEAK/HEAT가 켜져 있어도 된다. ESR 켠 뒤 200 ms 이내면 `DEADTIME` |
| 고장 중 RAMP(충전) | - | 거절 (`CONFLICT`) |
| DRAIN 끝난 뒤 disarm | 프로브도 끝남 | 고장은 그대로 유지. 다시 `ARM`하면 다음 펄스를 할 수 있다 |
| 안전 정지 | disarm 시 프로브 끝 | 하트비트 5 s 끊김, 전압 무효, 온도/전압/편차 한계, 누설 중 최저 셀 250 mV 미만 → 전부 끔 (`PROBE_LIMIT`) |

ESR 켠 뒤 60 ms 동안은 조용한 표본(quiet sample)을 받지 않는다. 릴레이 접점이 흔들리기 때문이다.

## 빌드

- avr-gcc 7.3.0 (Arduino AVR core 1.8.8, `eightanaloginputs`), `-Os -flto`, core는 `core.a` 아카이브로 링크
- 크기: `.text` 30442 + `.data` 144 = **30586 B** (0.1.9 이미지는 30632 B)
- **앱 한도는 30720 B다.** 이 Nano의 부트 섹션 퓨즈가 2 KB라서 0x7800부터는 쓸 수 없다
  (Optiboot 코드 자체는 0x7E00에 있지만 32256 B까지 쓸 수 있는 게 아니다). 남는 공간은 134 B다.
- 줄인 방법(동작은 그대로):
  - `Hal`의 소멸자를 protected·비가상으로 바꿨다. 가상 소멸자가 `operator delete` → avr-libc `malloc/free`(약 590 B)를 끌고 왔다.
  - core 오브젝트를 하나씩 링크하지 않고 아카이브로 링크한다(Arduino IDE와 같다). 안 쓰는 `tone`, `IPAddress` 등이 빠진다.
- 첫 빌드(31934 B)는 한도를 넘어 굽기 검증이 0x7800에서 실패했다. 굽기 전에 크기를 꼭 확인한다.

## 굽기

Pi에서 Nano로 가는 RESET 배선이 없어서 Pi(`/dev/serial0`)로는 손으로 RESET 타이밍을 맞춰야 하고 잘 안 된다.
Nano를 PC USB에 꽂고 Arduino IDE의 avrdude로 굽는 쪽이 확실하다(자동 리셋).

```
avrdude -C <avrdude.conf> -p atmega328p -c arduino -P COMx -b 115200 -D -U flash:w:CellGuardNano_Runtime_0.2.0.hex:i
```

## 검증 (호스트 시뮬레이터, Pi)

다음을 확인했다.
- 동시 실행: HEAT 3 + LEAK 3 + LEAK 1 + ESR 2. LEAK 3번째 셀은 `LIMIT`
- 고장 중 RAMP는 `CONFLICT`, 고장이 없으면 정상
- ESR 직후 DRAIN은 `DEADTIME`, 300 ms 뒤에는 정상
- `DISCHARGE 0` 후 disarm되어도 고장 유지. 재ARM → ESR → DRAIN 펄스를 3회 반복
- 개별 정지와 개별 타임아웃: HEAT 20 s, LEAK 60 s
- 하트비트 5 s 끊김 → 전부 끔 + DISARM
- 예전 호스트 테스트(`tests/host`)의 실패 목록이 0.1.9와 같다. 버전 문자열만 다르다
