# PowerOn Raspberry Pi 통합 설계

| 기준 | 이 브랜치의 설계 |
| --- | --- |
| 차량 제어기 | Raspberry Pi 4 Model B 한 대. 수동·자율 판단, 속도 제한, 장치 상태, 기록을 Pi에서 처리 |
| 조향 | 기존 HS-311 두 개를 제거하는 구성. 중앙 ROBOTIS XM430-W210-T 1개가 앞빔을 회전 |
| 후륜 | 좌우 브러시 DC 모터와 A/B 엔코더는 유지. 후륜 구동·카운트·속도 폐루프는 RoboClaw 2x7A에 맡김. 기본 통신은 USB, 대체 통신은 TTL UART |
| 거리 센서 | RPLIDAR A1M8-R5는 기존 USB 어댑터 사용. 장착 예정 SHARP IR 3개는 선택형 ADS1115로 읽음 |
| 로컬 PC | SSH 터널 너머의 Pi 제어 API에 접속. 센서와 모터의 장치 파일은 Pi가 소유 |
| 물리 검증 | 기존 Pi 라이다 USB 수신 기록 있음. 새 배선, 드라이버, 앞빔, 양쪽 후륜 조립과 주행은 현장 검증 대기 |

RoboClaw 2x7A는 새 후륜 드라이버의 설계 기준이다. 기존 L298N은 새 체계의 속도 명령·엔코더·통신 만료 처리를 제공하지 않아 이 배선에서 교체한다. 실제 모터 정격과 엔코더 커넥터는 모터마다 확인한다. 저장소의 24 V·620 RPM은 JGA25-370 교체 계획의 기록이다. RoboClaw는 제조사 안내에 따라 주 전원을 먼저 연결한 뒤 USB를 연결한다.

## 1. 전원과 구동 차단

| 회로 | 연결 | 조립 전 확인 |
| --- | --- | --- |
| Pi | 안정화 5 V / 3 A 이상 USB-C 전원 → Pi USB-C | 라이다와 USB 어댑터를 함께 연결했을 때 Pi 저전압 여부 |
| 다이나믹셀 | 별도 안정화 12 V 분기 → TTL 전원 허브 → XM430 3핀 VDD/GND | 허브 극성, 전류 여유, 전원선과 신호선 구분 |
| 후륜 | 실제 모터 정격에 맞춘 구동 전원 → 퓨즈·DC 정격 물리 차단 → RoboClaw B+/B− | 전원 허용 최대값, 회생에너지 흡수 및 과전류 설정. 실험실 전원은 제조사의 회생 대응 구성 검토 |
| 정지 | 작업자가 접근할 수 있는 물리 구동 차단. RoboClaw 작동 모드와 독립 통신 만료도 검증 | Pi 정지, USB 단절, 통신 만료에서 두 후륜이 실제로 정지하는지 바퀴를 띄워 확인 |

구동 차단은 적절한 정격으로 **양극 경로**에 둔다. USB·신호 접지가 남은 상태에서 구동 음극만 분리하지 않는다. 제조사 회생·프리차지 도면과 사용하는 전원을 대조한다. Pi 5 V나 3.3 V에서 모터 또는 다이나믹셀의 구동 전류를 공급하지 않는다. 12 V 조향 분기가 비상 차단에 함께 포함될지와 전원 차단 후 기구의 거동을 현장 시험에서 확인한다.

## 2. 포트와 종단

[앞빔 조향과 40핀 GPIO 배선 상세](steering-gpio.ko.md)에서 커넥터 방향, 조향 보정, ADC 전원 투입 순서를 확인한다.

[RoboClaw 2x7A 핀 배선도](rear-driver-pinout.svg)는 IMC404 보드 윗면의 나사 단자 순서와 엔코더 헤더의 방향을 표시한다. 주 전원 그림의 D1과 R1은 제조사 배터리용 회로를 따른다. 실제 모터와 엔코더의 정격 및 커넥터 핀을 대조한다. [Basicmicro 2x7A 보드 사진](https://resources.basicmicro.com/roboclaw-basics/)

| 출발 포트 | 연결 종단 | 용도 |
| --- | --- | --- |
| Pi USB-A | ROBOTIS U2D2 USB → U2D2 **3핀 TTL** → 3핀 TTL 전원 허브 → XM430-W210-T | Protocol 2.0 위치 읽기·조향. XM430 쪽 핀은 1 GND / 2 VDD / 3 DATA |
| Pi USB-A | RoboClaw USB CDC | Packet Serial. 설계 주소 0x80, 타임아웃 0.5초. 제품 리비전별 USB 만료 동작 실측 필요 |
| Pi 4B 물리 8·10·9번 | RoboClaw S1 신호·S2 신호·S1 GND | USB 사용이 어려울 때 선택하는 [TTL Packet Serial 연결](rear-uart.ko.md). 실제 저장 baud 사용 |
| RoboClaw M1A/M1B | 왼쪽 후륜 모터 두 단자 | 모터 극성은 좌우 각각 확인 |
| RoboClaw M2A/M2B | 오른쪽 후륜 모터 두 단자 | 모터 극성은 좌우 각각 확인 |
| RoboClaw EN1 A/B / EN2 A/B | 각각 왼쪽 / 오른쪽 엔코더 A/B | 엔코더 Vcc 전압과 A/B 출력 방식·전압을 확인 후 연결. 신호 기준 GND 공통. 커넥터 선색 미확인 |
| Pi USB-A | CP210x USB 어댑터 → RPLIDAR A1M8-R5 | 기존 장치와 표준 스캔 사용 |
| Pi 40핀 헤더 1, 3, 5, 6 | ADS1115 VDD, SDA, SCL, GND | IR 장착 시에만 연결. 3.3 V 전원·풀업, ADDR→GND, I²C 주소 0x48 |
| ADS1115 AIN0 / AIN1 / AIN2 | 왼쪽 / 전방 / 오른쪽 SHARP Vo의 1:2 분압 중점 | 센서는 별도 5 V 안정화 분기. 각 채널 Vo—10 kΩ—AIN—10 kΩ—GND. ADC 입력에서 최대값 실측 |

기존 장비에 적힌 `c2d2`의 실물 모델은 미확인이다. 이 설계의 U2D2는 ROBOTIS USB 통신 변환기이며 모터 전원은 TTL 전원 허브로 공급한다. 엔코더 전원을 RoboClaw의 5 V에서 받는 구성은 엔코더 정격이 맞을 때만 사용한다. USB 장치는 Pi에서 실제 `/dev/serial/by-id/` 경로를 확인해 좌우 또는 역할을 바꾸지 않도록 기록한다.

## 3. 실물 대조 순서

1. 모터와 어댑터 라벨, 단자 실크, 모터 전원 정격, 엔코더 A/B 및 신호 전압을 먼저 확인한다. Pi·RoboClaw·허브의 전원 극성은 케이블 연결 전에 측정한다.
2. 후륜을 분리한 상태에서 Pi와 다이나믹셀 위치 조회부터 확인한다. 토크를 끄고 직진·물리 간섭 전 좌우 세 위치의 틱을 기록한다. 세 위치가 같은 단회전 범위 안에 있는지 대조한다. 현재 코드는 모터 축과 앞빔이 1:1로 회전하는 직결 구조를 전제로 한다. 실제 앞바퀴 방향을 여러 각도에서 측정해 이 관계를 확인한 뒤 주행에 사용한다.
3. 정지 입력과 모터 전원 차단을 확인한 뒤, 후륜을 띄운 상태에서 엔코더 손회전·부호, 모터 방향, RoboClaw 속도 루프 및 USB 만료를 확인한다. 설정값 읽기만으로 물리 만료 시험을 대체하지 않는다.
4. 적재 상태에서 차를 직진으로 밀고 좌우 원시 카운트, 이동 거리, 후륜 윤거와 축간거리를 기록한다. 이후 저속에서 정지거리·조향 끝 위치·LiDAR 가시성을 확인한다.

| 작업 기록 | 현장에서 남길 값 |
| --- | --- |
| 후륜 두 채널 | 모터 모델과 정격, 각 커넥터의 Vcc/GND/A/B, 공급 전압과 전류 제한, 전진 카운트 부호 |
| 앞빔 조향 | 어댑터와 허브 모델, 실제 모터 ID와 baud, 직진·좌끝·우끝 틱 및 각 끝의 바퀴 각도 |
| 통신과 차단 | Pi의 장치 경로, `--probe` 결과, 후륜 출력이 꺼진 때와 바퀴가 멈춘 때, USB·Wi-Fi·전원 차단 시험 조건 |

## 4. 소프트웨어 분리와 인수 조건

- Pi 배포 프로그램은 보정 전 장치 조회, 명시적 활성화, 좌우 독립 목표속도, 조향 범위, 고장 정지, LiDAR 및 선택형 IR, 로컬 기록을 제공한다. 속도 변환 기준은 좌우 실측 m/count다. 임의의 기본 보정값으로 실차 출력이 켜지지 않아야 한다.
- PC 프로그램은 상태·보정값을 표시하고 수동 명령·정지·자율주행 요청을 보낸다. 일반 네트워크 권한을 가진 다른 연결이 제어권을 넘겨받을 수 없어야 한다. 연결이 끊기면 Pi의 명령 유효시간으로 구동을 해제한다.
- 자율주행은 기존 LiDAR 경로 계산을 Pi에서 재사용한다. PC 연결, 센서 데이터, 장치 응답, 캘리브레이션 중 하나가 끊겼을 때 이전 주행을 자동 재개하지 않는다.
- 검증은 Pi 없이 모의 후륜·조향·스캔으로 재현하고, 실제 Pi와 배선을 연결한 뒤에는 위의 실물 대조 순서를 따로 확인한다.

## 근거

- [프로젝트 장비와 실물 기록](../../hardware/README.md) · [기존 배선과 후륜 시험](../current-wiring.ko.md)
- [Raspberry Pi 4 제품 사양](https://www.raspberrypi.com/products/raspberry-pi-4-model-b/specifications/) · [ROBOTIS XM430-W210](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/) · [ROBOTIS U2D2](https://emanual.robotis.com/docs/en/parts/interface/u2d2/)
- [Basicmicro 2x7A 데이터시트](https://downloads.basicmicro.com/docs/roboclaw_datasheet_2x7A.pdf) · [Packet Serial 명령 설명서](https://downloads.basicmicro.com/docs/roboclaw_user_manual.pdf) · [Basicmicro 배선·전원 조건](https://resources.basicmicro.com/manual/roboclaw/operational-requirements/) · [Basicmicro USB 제어](https://resources.basicmicro.com/manual/roboclaw/usb-control/)
- [TI ADS1115](https://www.ti.com/product/ADS1115) · [SHARP GP2Y0A21YK0F](https://global.sharp/products/device/lineup/data/pdf/datasheet/gp2y0a21yk_e.pdf)
- [SLAMTEC RPLIDAR 통신 명세](https://bucket.download.slamtec.com/f010c72be308cdc618e91746d643278185ed02b2/LR001_SLAMTEC_rplidar_protocol_v2.2_en.pdf)
