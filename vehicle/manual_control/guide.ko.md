# 차량 Wi-Fi 수동 조종

`python -m vehicle.nano`은 접속한 Nano의 상태를 읽어 듀얼 후륜과 기존 중앙 후륜 조종을 자동으로 선택합니다. [엔코더 조회와 후륜 보정](../firmware/dual-rear.ko.md#설정과-시험-순서)

## 조종기 실행

후륜 엔코더를 보정할 때는 같은 Wi-Fi에서 `python -m vehicle.nano --calibrate-encoders`를 실행합니다. 양쪽 카운트는 자동으로 기록하고 실제로 민 거리만 입력합니다. [거리 보정과 저장](../../hardware/control-parameters.ko.md#후륜-보정)

1. Nano USB를 연결하고 PC를 **poweron** Wi-Fi에 연결합니다.
2. 다른 조종기가 실행 중이면 그 창에서 `Q`로 종료합니다. 한 번에 한 조종기만 사용합니다.
3. [control-car.cmd](control-car.cmd)를 더블 클릭합니다. Python 표준 라이브러리만 사용하므로 조종기용 추가 패키지 설치는 필요 없습니다.

PowerShell에서 직접 실행할 수도 있습니다.

```powershell
Set-Location 'C:\Users\user\Arduino\Nano_33_IoT'
py -3 -m vehicle.nano
```

Windows 자동 검색은 기본 UDP 브로드캐스트와 각 IPv4 인터페이스의 서브넷 브로드캐스트를 함께 사용합니다. 자동 검색이 실패하면 현재 Nano의 IP로 직접 연결합니다. 아래 주소는 이전 시험 예시입니다.

```powershell
py -3 -m vehicle.nano --host 192.168.50.222
```

`Connected to Nano 33 IoT` 이후 펌웨어 모드에 맞는 키 안내가 표시됩니다. 접속과 정상 종료 시 Nano가 모터 정지와 서보 중앙 명령을 적용합니다.

## 듀얼 후륜 키

| 키 | 동작 |
|---|---|
| W / S | 전진 쪽으로 속도 증가 / 후진 쪽으로 속도 감소. 계속 움직이려면 반복 입력 |
| A / D / C | 좌·우로 2도씩 조향 / 조향 중앙 |
| X / Space | 양쪽 모터 정지 |
| I / 0 / - | 모터 정지와 조향 중앙 |
| R / N / P / L | 후륜·조향 상태 / 네트워크 / LED 핑 / 거리 센서 |
| M | 영상 동기화나 시험 조건 변경을 위한 로그 마커 |
| Q / Esc | 정지와 조향 중앙을 요청하고 종료 |

`W/S` 입력이 1초 동안 없으면 모터 출력을 끕니다. 정·역방향 전환은 0에서 한 번 멈추며, Nano가 두 바퀴의 정지를 확인한 뒤 다음 입력으로 출발합니다. `R`에서 `ready=1`이면 속도 제어가 가능하며, 좌우 카운트·목표 속도·실측 속도·PWM과 `fault`를 확인할 수 있습니다. 보정 전에는 모터 출력이 잠겨 있어 조향과 상태 조회만 가능합니다.

상세 기록을 지원하는 Nano에서는 조종 중과 정지 후에도 해당 표본을 회차에 저장합니다. `--telemetry-hz`로 수집 빈도를 바꿀 수 있습니다. [실차 로그와 분석](../drive_data/guide.ko.md#실차-분석용-상세-기록)

## 기존 중앙 후륜 키

라이다 자율주행과 수동조종을 한 창에서 전환하려면 [Pi의 통합 조종 모드](../../lidar/autopilot/guide.ko.md#자율주행과-수동조종-전환)를 사용합니다.

| 키 | 동작 |
|---|---|
| R | 현재 명령 상태 조회; 처음에는 `enabled=0` 확인 |
| N | Wi-Fi / TCP / UDP 상태 조회 |
| P | 내장 LED 켜기/끄기와 `PONG` 응답 |
| 1 / G | 실제 센서 기반 자율주행 시작 요청; 펌웨어의 주행 활성화 설정과 정상 센서 입력 필요 |
| 0 / - | 자율주행 해제 + 모터 정지 + 조향 중앙; 기존 W/S/A/D 수동 제어로 복귀 |
| B | 자율주행 상태와 계산 목표 조회 |
| L | 세 SHARP 센서의 원시 ADC·전압·거리·상태 조회 |
| A / D | 중심 조향각 좌 / 우, 한 번에 2도; 좌우 바퀴 각도는 Nano가 각각 계산 |
| C | 조향 중앙; 현재 모터 명령 유지 |
| W / S | 모터 정/역방향 명목 전압 조정; 정지에서 첫 명령은 ±7 V |
| X / Space | 모터 정지 |
| I | 모터 정지 + 조향 중앙 |
| Q / Esc | 정지 + 중앙을 요청하고 종료 |

먼저 모터 전원이 분리된 상태에서 `R`, `N`, `P`로 통신을 확인합니다. **키를 놓아도 모터 명령이 유지됩니다.** 정지는 `X` 또는 Space입니다. ±7 V는 측정 전압이 아닌 PWM 계산값입니다. 모터 전원/정격/배선 확인 후 바퀴를 띄운 짧은 시험이 필요합니다. Nano 리셋이나 USB 분리 중 정지는 소프트웨어로 보장되지 않으므로 모터 전원 차단 수단을 사용합니다.

자율주행 기능이 있는 스케치에서 `X/Space/I`는 자율주행도 취소하며, 수동 구동·조향 키 역시 수동 제어로 전환합니다. 가상 입력 계산은 `python -m vehicle.nano --preview-csv vehicle/ir_wall_following/examples/ir_wall_follow_preview.csv`로 실행합니다. `AUTO TEST`는 목표를 모터·서보에 적용하지 않지만 기존 접속/종료 시 서보 중앙 명령은 적용됩니다.

`1`은 Nano의 IR 기반 `AUTO START`를 요청하고, `0`과 `-`는 `IDLE`을 보냅니다. 두 전환에서 수동 속도·조향 기억값을 0으로 초기화합니다. 이 조종기에서 IR 자율주행은 센서 장착·보정과 펌웨어 활성화가 필요합니다. `--sensors` 전용 모니터는 센서 조회에 사용합니다.

[펌웨어 업로드](../firmware/upload.ko.md) · [차량 배선](../firmware/wiring.ko.md) · [센서 연속 표시](../sensor_monitor/guide.ko.md#powershell-연속-표시)

## 앞바퀴 조향 선택

`python -m vehicle.nano`을 실행한 뒤 1(기존 서보 2개) 또는 2(중앙 다이나믹셀 앞빔)를 선택한다. `python -m vehicle.nano --steering servo` 또는 `python -m vehicle.nano --steering dynamixel`로 메뉴를 건너뛸 수 있다. 보정 전에는 다이나믹셀 선택 시 현재 위치를 출력하고 종료한다. 같은 연결에서 방식을 바꾸려면 종료 후 다시 실행한다. [배선과 보정](../../hardware/components/steering.ko.md)
