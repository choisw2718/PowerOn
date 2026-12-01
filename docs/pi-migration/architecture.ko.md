# PowerOn Raspberry Pi 통합 설계

| 기능 | 구성 |
| --- | --- |
| 조향 | Pi USB → U2D2 → 12 V TTL 허브 → 중앙 XM430-W210-T |
| 후륜 | Pi GPIO PWM·방향 → L298N → 기존 좌우 모터 |
| 엔코더 | 좌우 A/B → 3.3 V 레벨 회로 → Pi GPIO |
| LiDAR | Pi USB → CP210x → RPLIDAR A1M8-R5 |
| IR 선택 | Pi I²C → ADS1115 → 분압한 센서 출력, 센서는 별도 5 V |
| PC | SSH 터널 → Pi 상태·보정·수동·자율·정지 API |

[후륜 핀·점퍼·전원·속도 보정](rear-l298n.ko.md) · [앞빔과 IR 배선](steering-gpio.ko.md)

## 1. 전원과 구동 차단

L298N 로직은 별도 5 V, 모터는 실제 정격의 구동 전원을 사용합니다. Pi는 USB-C 5 V / 3 A 이상, XM430은 별도 12 V입니다. 신호 접지는 공통이며 모터 전류가 Pi 접지선을 거치지 않게 배선합니다. ENA/ENB 점퍼를 제거하고 각각 10 kΩ 풀다운을 연결합니다. 5V-EN 레귤레이터 점퍼와 로직 전원 방식은 실물 모듈에서 확인합니다.

L298N에는 자체 통신 만료가 없습니다. Pi 정상 동작 중 소프트웨어 만료·고장 정지를 제공하며 SIGKILL·OS 정지·GPIO 데몬 장애는 외부 하드웨어 차단으로 보호해야 합니다.

실물 배선, 모터 정격과 방향, 엔코더 레벨과 환산값, 조향 범위, 정지거리·전류·발열 및 차단 시험은 현장 검증 대기입니다.

[ST L298 데이터시트](https://www.st.com/resource/en/datasheet/l298.pdf) · [XM430 매뉴얼](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/)
