# 후륜 엔코더 시험

후륜 바퀴를 손으로 돌려 카운트를 확인하려면 **PC와 Nano 33 IoT를 데이터 USB 케이블로 연결하고, 시험할 쪽 엔코더 한 개에 Vcc·GND·A·B 네 선을 연결**하면 됩니다. 모터 두 선은 드라이버에서 분리해 서로 닿지 않게 두고, 모터와 서보 전원은 꺼 둡니다. L298N, 라이다, Raspberry Pi 없이 시험할 수 있습니다.

## 엔코더 단독 배선

Nano와 엔코더의 전원을 끈 상태에서 작업합니다. 좌우는 차량의 전진 방향 기준입니다. 차량에 달린 하네스의 선색과 커넥터 순서, 엔코더 공급 전압과 출력 방식은 주문 옵션의 배선도에서 확인합니다. 차량 기록의 **24 V는 모터 구동 정격**입니다. [후륜 부품과 주문 사양](../../hardware/components/propulsion.ko.md)

| 엔코더 선 | 왼쪽 후륜 | 오른쪽 후륜 |
| --- | --- | --- |
| `A` | Nano `D3` | Nano `A5` |
| `B` | Nano `D11` | Nano `A7` |
| `Vcc` | 엔코더 사양에 맞는 전원의 `+` | 엔코더 사양에 맞는 전원의 `+` |
| `GND` | 전원 `−` 및 Nano `GND` | 전원 `−` 및 Nano `GND` |

- **엔코더에도 전원이 필요합니다.** Vcc는 센서 회로에 전력을 공급하고, 공통 GND는 Nano가 A/B의 HIGH와 LOW를 읽는 기준입니다. 엔코더가 3.3 V 공급을 지원하고 전류가 보드 전원 범위 안이면 Nano `3V3`에서 공급할 수 있습니다. 5 V 전용 센서라면 안정화된 5 V를 Vcc에 공급합니다. Nano의 `5V` 핀은 기본 상태에서 USB 5 V가 나오지 않습니다. [Arduino Nano 33 IoT 데이터시트](https://docs.arduino.cc/resources/datasheets/ABX00027-datasheet.pdf)
- **A/B는 Nano에 들어올 때 3.3 V 로직이어야 합니다.** 5 V 푸시풀 출력에는 5→3.3 V 레벨 변환을 사용합니다. 오픈 컬렉터·오픈 드레인이라면 엔코더 쪽 5 V 풀업이 없는지 확인하고 3.3 V로 풀업합니다. 펌웨어는 내부 풀업을 켜지 않습니다. Nano의 `A5`에는 보드의 3.3 V I²C 풀업이 있으므로 양쪽 채널의 실제 회로를 확인합니다. 이 핀을 우측 A에 쓰는 동안 I²C SCL로 쓰지 않습니다. [Arduino 핀 배치도](https://docs.arduino.cc/resources/pinouts/ABX00027-full-pinout.pdf) · [Arduino 회로도](https://docs.arduino.cc/resources/schematics/ABX00027-schematics.pdf)
- 보드 단자나 출력 전압이 불명확하면 A/B를 Nano에 연결하기 전에 주문처 핀맵을 확보하고, 확인한 전원으로 센서를 켜서 천천히 돌리면서 오실로스코프로 각 채널의 전압과 전이 순서를 확인합니다.

## USB로 시험하기

1. Nano에 듀얼 후륜 설정의 `PowerOnNano`가 올라가 있으면 USB 조회를 바로 실행할 수 있습니다. 처음 설치하거나 Wi-Fi·서보 동작을 끄고 확인하려면 [USB 전용 시험 빌드](#시험용-펌웨어-빌드)를 사용합니다.
2. 저장소 루트에서 `python -m vehicle.nano --encoder-usb`를 실행하거나 Windows에서 `launchers/Encoder Test.lnk`를 엽니다. 처음 한 번 `pyserial`이 필요하면 `python -m pip install pyserial`을 실행합니다.
3. 바퀴를 띄우고 한쪽을 천천히 한 방향으로 돌린 뒤 반대로 돌립니다. 해당 쪽 `count`의 증감 방향이 바뀌고 멈췄을 때 값이 유지되는지 봅니다. 다른 쪽도 같은 방식으로 시험합니다. 기어 저항이 큰 경우 억지로 돌리지 않습니다. 종료는 `Ctrl+C`입니다.

실행 모드의 Nano가 한 대면 COM 포트를 자동으로 고릅니다. `python -m vehicle.nano --encoder-usb COM6`처럼 현재 포트를 직접 지정할 수도 있습니다. 포트 목록에서는 **Enter**로 다시 검색하고 **Q**로 종료합니다. 부트로더 포트만 보이면 RESET을 한 번 누르고 재검색합니다. 응답이 멈추면 같은 COM 포트를 쓰는 시리얼 모니터를 닫고 데이터 USB 케이블을 뺐다가 다시 연결합니다. 포트를 자동으로 골랐다면 같은 콘솔에서 **Enter**로 재시도할 수 있습니다.

화면은 갱신되는데 돌린 쪽 `count`가 그대로라면 센서 Vcc와 공통 GND를 먼저 확인하고, 손으로 돌릴 때 Nano 핀에서 A와 B가 각각 HIGH와 LOW를 오가는지 확인합니다. 한 채널만 바뀌면 `+1`과 `−1`이 반복돼 화면에서 거의 제자리로 보일 수 있습니다.

## 카운트가 만들어지는 과정

JGA25-370 계열의 자석식 엔코더 옵션은 회전하는 자석의 자기장 변화를 센서가 읽습니다. 차량 코드는 A와 B 두 디지털 신호의 위상 차를 이용하는 증분형 엔코더로 처리합니다. 예를 들어 현재 코드에서 `AB=00 → 01 → 11 → 10 → 00`은 `+4`, 역순은 `−4`입니다. 각 채널의 상승·하강을 모두 읽는 **x4 카운트**입니다. 방향이 바뀌면 카운트를 더하는 방향도 바뀝니다. [ASLONG 자석식 엔코더 모델 예](https://www.aslongdcmotor.com/sale-14437428-25mm-encoder-small-dc-gear-motors-high-torque-6v-60rpm-permanent-magnet.html) · [Microchip A/B 신호 설명](https://onlinedocs.microchip.com/oxy/GUID-954122A4-C243-4CDD-AAB7-64D199581D04-en-US-5/GUID-96E15BCB-15F0-4DC6-876D-66EBF4B40CC7.html)

- `count`는 Nano가 시작된 뒤의 부호 있는 순이동량입니다. 바퀴를 앞뒤로 움직이면 서로 상쇄될 수 있고, 재부팅하면 0부터 시작합니다.
- `invalid`는 `00 → 11`처럼 두 비트가 한꺼번에 바뀐 것으로 읽힌 경우의 누계입니다. 해당 전이는 `count`에 더하지 않습니다. 전이 누락이나 전기적 잡음을 진단하는 단서이며 `invalid=0`이어도 카운트 누락이 없었는지는 별도로 확인해야 합니다. 연결하지 않은 쪽의 입력은 떠 있을 수 있으므로 그쪽 값은 판정에서 제외합니다. [카운트 구현](PowerOnNano/src/motor/DualRear.cpp) · [x4 전이표](PowerOnNano/src/motor/RearSpeedControl.h)

| 단계 | 주기 |
| --- | --- |
| Nano의 A/B 카운트 | A/B 핀의 엣지에서 인터럽트로 누적합니다. 바퀴 1회전당 x4 카운트가 `N`이고 바퀴가 `RPM`으로 돌면 초당 `N × RPM / 60`개의 엣지가 들어옵니다. |
| 일반 듀얼 후륜의 속도 계산 | 메인 루프에서 약 10 ms 간격(목표 약 100 Hz)으로 좌우를 함께 읽고 실제 경과 시간으로 속도를 계산해 필터링합니다. |
| PC 시험 화면 | USB와 Wi-Fi 모두 응답을 읽고 0.5초 쉬므로 초당 약 2회 표시합니다. USB와 Wi-Fi 시험 빌드는 조회 요청을 받았을 때 누적 카운트를 복사합니다. |

## 회전당 카운트와 정확도

**주행 거리 보정은 적재한 차를 직선으로 한 번 밀면 됩니다.** 모터 전원을 끄고 같은 구간의 이동거리와 양쪽 원시 `count` 변화를 사용합니다. 아래 회전 수 시험은 바퀴 각도나 엔코더 분해능 자체를 알고 싶을 때 사용합니다. [최소 실측과 자동 환산](../../hardware/control-parameters.ko.md#후륜-보정)

1. 바퀴와 고정물에 기준 표시를 붙이고 `count`와 `invalid`의 초기값을 적습니다.
2. 같은 방향으로 천천히 5~10바퀴 돌려 기준 표시에 맞추고 정지합니다. `|끝 count − 시작 count| ÷ 바퀴 회전 수`가 바퀴 1회전당 x4 카운트 `N`입니다. 양쪽에서 반복해 결과의 재현성과 전진 방향의 카운트 부호를 확인하고, `invalid`가 늘었는지 봅니다. 기어 유격의 영향을 줄이려면 측정 중 방향을 바꾸지 않습니다.
3. `N`을 알면 1카운트는 바퀴 각도 `360° / N`, 유효 바퀴 둘레가 `C`이면 지면 이동거리로 환산해 `C / N`입니다. 속도는 `Δcount × C / (N × Δt)`로 계산합니다. 저속에서는 짧은 시간에 관측되는 카운트가 적어 속도값이 계단처럼 변할 수 있으며, 바닥에서의 실제 이동에는 타이어 미끄러짐도 영향을 줍니다.

현재 실차 프로필의 좌우 `counts_per_rev`와 `rollout_m`은 0으로, 실물 각도·거리·속도 정확도와 최대 무누락 수신 속도는 미확인입니다. 모터축 한 채널의 1주기 기준 PPR이 주어지고 엔코더가 감속기 앞에 있다면 바퀴 1회전당 카운트는 `PPR × 4 × 감속비`로 추정할 수 있습니다. 이미 x4로 표기된 수치에는 4를 다시 곱하지 않습니다. [현행 프로필](../../hardware/control_profile.json)

2026-11-23 기록에서 왼쪽은 모터 전원을 분리한 시험에서 `count`가 `0 → 4`, `invalid`가 1회로 기록됐습니다. 12 V 벤치 펄스 시험에서는 왼쪽의 작은 카운트 변화까지 확인했습니다. 오른쪽은 당시 미연결이었고 좌우 연속 회전과 주행 속도에서의 정확도는 미확인입니다. [실물 시험 기록](../../docs/development-log.ko.md#jga25-370-듀얼-후륜-펌웨어와-벤치-명령)

## 시험용 펌웨어 빌드

시험 빌드도 [PowerOnNano.ino](PowerOnNano/PowerOnNano.ino)를 사용합니다. 모터 출력 핀은 LOW로 시작하고 서보 신호는 시작하지 않습니다. 업로드 중에는 모터와 서보 전원을 분리합니다. 이미 USB 조회가 되는 보드라면 위의 조회 단계부터 시작할 수 있습니다.

저장소 루트에서 실행합니다. `COM6`은 예시이므로 현재 Nano 포트로 바꿉니다. Arduino CLI의 보드 코어와 라이브러리는 [일반 펌웨어 업로드 안내](upload.ko.md#업로드가-필요한-경우)를 따릅니다.

```powershell
arduino-cli compile --fqbn arduino:samd:nano_33_iot --build-path build/encoder-tests/usb --build-property "compiler.cpp.extra_flags=-DPOWERON_ENCODER_BENCH -DPOWERON_ENCODER_BENCH_USB_ONLY" vehicle/firmware/PowerOnNano
arduino-cli upload --port COM6 --fqbn arduino:samd:nano_33_iot --input-dir build/encoder-tests/usb vehicle/firmware/PowerOnNano
python -m vehicle.nano --encoder-usb
```

USB 전용 빌드는 Wi-Fi 모듈을 리셋 상태로 유지하며 개인 `wifi_secrets.h` 없이 컴파일할 수 있습니다. Wi-Fi 시험 빌드는 개인 Wi-Fi 설정을 준비하고 다음 명령을 사용합니다.

```powershell
arduino-cli compile --fqbn arduino:samd:nano_33_iot --build-path build/encoder-tests/wifi --build-property "compiler.cpp.extra_flags=-DPOWERON_ENCODER_BENCH" vehicle/firmware/PowerOnNano
arduino-cli upload --port COM6 --fqbn arduino:samd:nano_33_iot --input-dir build/encoder-tests/wifi vehicle/firmware/PowerOnNano
python -m vehicle.nano --encoder-test
```

Wi-Fi 자동 검색이 실패하면 `--host NANO_IP`를 추가합니다. Wi-Fi 시험 빌드의 메인 루프가 약 16초 정체되면 보드가 재부팅될 수 있으며 새 TCP 연결의 `STATUS`에서 `watchdog_reset=1`을 확인할 수 있습니다. 일반 주행 모드로 돌아가려면 [시험 옵션 없이 빌드·업로드](upload.ko.md#업로드가-필요한-경우)합니다. 일반 주행 빌드의 Wi-Fi 조회는 연결·종료 때 조향을 중앙으로 움직일 수 있습니다.

## 관련 파일

| 역할 | 위치 |
| --- | --- |
| Windows 실행 | `launchers/Encoder Test.lnk` · [바로가기 생성 스크립트](../../launchers/New-Shortcuts.ps1) |
| PC의 USB·Wi-Fi 카운트 조회 | [rear_drive.py](../manual_control/rear_drive.py) |
| Nano의 A/B 인터럽트와 카운트 | [DualRear.cpp](PowerOnNano/src/motor/DualRear.cpp) |
| PC에서 실행하는 A/B 디코딩 단위 테스트 | [rear_speed_test.cpp](tests/motor/rear_speed_test.cpp) · `python tests/run_all.py` |
| 로컬 빌드와 이전 시험 기록 | `build/encoder-tests/usb`, `build/encoder-tests/wifi`, `build/encoder-tests/archive/2026-11-23` |

날짜별 보관 폴더에는 당시 빌드 산출물과 로그가 있습니다. 새 시험의 업로드 파일은 위 빌드 명령으로 생성합니다.
