# PowerOn

이 브랜치는 2026-12-07에 개발을 종료한 PowerOn 프로젝트의 백업입니다. Pi 전환 코드, 배선 자료, 가상·실물 시험 기록을 보관합니다. MDD10A는 왼쪽 모터가 움직이는 것까지 확인했으며, 엔코더 신호와 실차 주행은 검증 전입니다. [개발 및 실물 시험 기록](docs/development-log.ko.md) · [L298N 후륜 배선 이미지](output/PowerOn-L298N-motor-photo.ko.png)

이 브랜치의 차량 제어는 Raspberry Pi 4B에서 실행합니다. 중앙 다이나믹셀 앞빔으로 조향하고 좌우 후륜은 **L298N A/B 채널**을 Pi GPIO로 구동하고, 엔코더 A/B를 Pi에서 읽어 PI 속도 제어를 합니다. 로컬 PC는 별도 프로그램으로 접속합니다. [Pi 프로젝트 안내와 배선도](docs/pi-migration/README.ko.md) · [L298N 핀 배선·보정](docs/pi-migration/rear-l298n.ko.md)

현재 Pi 전환은 소프트웨어·가상 GPIO 검증 단계입니다. 보정 전 실물 구동은 잠기며, 새 배선의 전류·발열·정지거리는 현장 확인이 필요합니다.

| 작업 | 명령 |
| --- | --- |
| 차량의 Pi에서 제어 서비스 실행 | `python -m vehicle.pi --hardware --config /etc/poweron/vehicle.toml` |
| 로컬 PC에서 상태 확인 및 조종 | `python -m vehicle status` · `python -m vehicle` |
| 장치 없이 통신 시험 | `python -m vehicle.pi --mock` |
| 저장한 주행 분석 | `python -m vehicle.drive_data analyze <회차 폴더>` |

## Nano 구성 참고

Arduino Nano 33 IoT가 차량의 모터와 조향을 제어합니다. Windows에서 Wi-Fi로 차량을 조종하거나 라이다 화면을 확인하고, Raspberry Pi에서 라이다 벽 추종을 실행할 수 있습니다. 시뮬레이터와 벤치마크는 가상 트랙에서 동작합니다.

## 듀얼 후륜 구동

- **교체 계획** · 좌우 후륜에 **JGA25-370 (24 V, 무부하 620 RPM)** 모터를 한 개씩 장착할 예정입니다. [주문 사양과 장착 확인 항목](hardware/components/propulsion.ko.md)을 확인합니다. 펌웨어는 듀얼 후륜을 기본 선택하며 보정 전에는 구동이 잠겨 있습니다. 기존 중앙 후륜으로 복귀하려면 배선을 원래 구성으로 되돌리고 공용 프로필의 `dual_rear.selected`를 `false`로 설정해 헤더를 재생성하고 다시 빌드합니다.
- **부품과 배선** · 기존 L298N A/B는 모듈과 실제 모터의 정격을 확인한 뒤 벤치 시험에 사용할 수 있습니다. 엔코더 입력, 제한 조건과 절차는 [듀얼 후륜 배선·보정](vehicle/firmware/dual-rear.ko.md)에 있습니다. Li-Po 선정은 보류합니다.
- **속도 제어** · 각 엔코더의 카운트로 후륜 선속도를 추정해 좌우 PWM을 독립 보정합니다. 직선에서는 두 후륜의 목표 선속도를 같게 하고, 코너에서는 조향각과 실측 후륜 윤거로 각 목표 선속도를 계산합니다.
- **최소 실측** · 지금 줄자로 잴 값은 축간거리, 뒤 타이어 중심 간격, 차를 앞으로 민 거리입니다. 한 번 민 기록으로 좌우 엔코더의 거리 환산값과 부호가 계산됩니다. 모터 전압·방향은 구동 전에 확인하고, 라이다 외곽·정지·선회 시험은 장착 후에 합니다. [실측 순서와 계산식](hardware/control-parameters.ko.md)

## 실행

Windows에서는 [PowerShell 바로가기 모음](launchers/)에서 원하는 `.lnk`를 더블 클릭합니다. `PowerOn PowerShell.lnk`는 저장소 루트에서 PowerShell을 열며, 기능별 바로가기는 해당 기능을 실행한 뒤 PowerShell 창을 유지합니다. `LiDAR SSH Preview.lnk`는 Pi에서 받은 스캔을 10초 동안 사용해 조향과 출력을 미리 계산합니다.

프로젝트 위치를 옮겼거나 바로가기를 새로 만들 때는 저장소 루트에서 PowerShell 7로 `.\launchers\New-Shortcuts.ps1`을 실행합니다.

다음 명령은 저장소 루트에서 실행합니다.

| 작업 | 명령 또는 파일 | 안내 |
| --- | --- | --- |
| Nano 펌웨어 | [PowerOnNano.ino](vehicle/firmware/PowerOnNano/PowerOnNano.ino) | [업로드](vehicle/firmware/upload.ko.md) · [배선과 조향 보정](vehicle/firmware/wiring.ko.md) |
| 수동 조종 | `python -m vehicle.nano` 또는 [control-car.cmd](vehicle/manual_control/control-car.cmd) | [듀얼·중앙 후륜 자동 인식과 조종 키](vehicle/manual_control/guide.ko.md) |
| 듀얼 후륜 확인 | `python -m vehicle.nano --rear-status` | [엔코더 조회·벤치 펄스·폐루프 속도 시험](vehicle/firmware/dual-rear.ko.md#설정과-시험-순서) |
| 후륜 엔코더 시험 | `Encoder Test.lnk`, USB `python -m vehicle.nano --encoder-usb`, Wi-Fi `python -m vehicle.nano --encoder-test` | [센서 단독 배선, 빌드, 카운트 확인](vehicle/firmware/encoder-test.ko.md) |
| 후륜 엔코더 보정 | `python -m vehicle.nano --calibrate-encoders` | [차를 한 번 밀어 좌우 환산값을 확인하고 저장](hardware/control-parameters.ko.md#후륜-보정) |
| IR 센서 모니터 | `python -m vehicle.nano --sensors` | [설정과 PowerShell 실행](vehicle/sensor_monitor/guide.ko.md) |
| IR 벽 추종 미리보기 | `python -m vehicle.nano --preview-csv vehicle/ir_wall_following/examples/ir_wall_follow_preview.csv` | [IR 벽 추종](vehicle/ir_wall_following/guide.ko.md) |
| 라이다 레이더 | `python -m lidar.radar` 또는 [lidar-radar.cmd](lidar/radar/lidar-radar.cmd) | [RPLIDAR와 Pi 설정](lidar/acquisition/setup.md) · [레이더 사용법](lidar/radar/guide.md) |
| 라이다 자율주행 | `python -m lidar.autopilot` | [미리보기와 Pi 배포](lidar/autopilot/guide.ko.md) · [경로 계획](lidar/autopilot/planning/track-planning.ko.md) |
| 기록으로 출발·정지 검증 | `python -m lidar.autopilot --replay-drive --session "주행 데이터/회차폴더"` | [오프라인 주행 판단 재생](lidar/autopilot/guide.ko.md#저장된-스캔으로-주행-판단-검증) |
| 라이다 자율·수동 전환 | `--drive --interactive`에서 Nano의 후륜 구성을 확인해 듀얼 후륜 속도 명령 또는 단일 후륜 PWM 명령을 사용합니다. | [키와 자동 복귀](lidar/autopilot/guide.ko.md#자율주행과-수동조종-전환) |
| 트랙 시뮬레이터 | `python -m simulation.track` 또는 [lidar-simulator.cmd](simulation/track/lidar-simulator.cmd) | [코스 목록](simulation/track/guide.ko.md#코너별-순환-트랙) · [트랙과 센서 설정](simulation/track/guide.ko.md) |
| 벤치마크 | `python -m simulation.benchmark` | [반복 시험과 결과 해석](simulation/benchmark/guide.ko.md) |
| 테스트 | `python tests/run_all.py` | Python 3, 호스트 g++, 라이다 Python 테스트용 pyserial |

개인 Wi-Fi 설정은 펌웨어 스케치의 `wifi_secrets.h`에 저장합니다. 신규 설정은 [공개 예시](vehicle/firmware/PowerOnNano/wifi_secrets.example.h)를 복사해 만듭니다.

## 차량 하드웨어

[부품별 장착 상태](hardware/README.md), [차체 치수와 제어 기준](hardware/control-parameters.ko.md), [시뮬레이션·제어 공용 프로필](hardware/control_profile.json)은 `hardware/`에서 관리합니다.

차체와 동역학 실측 전에는 `python -m lidar.autopilot --provisional`로 목표 속도 0.15 m/s 이하의 계획을 미리 확인할 수 있습니다. 듀얼 후륜 실차 출력은 Nano의 구동 보정이 완료된 프로필에서 활성화됩니다. [임시 프로필 실행 방법](lidar/autopilot/guide.ko.md#실측값-입력-전-실행)

앞바퀴는 각각 서보로 조향하며, 뒷바퀴에는 모터와 엔코더를 각각 장착할 계획입니다. 차체 설계 기준은 `body-3.5.f3d`의 150 × 200 mm입니다. 네 바퀴 모델에서 좌우 접지 차이, 모터 고착, 엔코더 단절, 벽 반사와 문턱을 시험할 수 있습니다. [가상 트랙](simulation/track/guide.ko.md) · [조건별 벤치마크](simulation/benchmark/guide.ko.md)

## 주행 데이터

노트북 수동 조종과 Pi 라이다 실행은 프로젝트의 `주행 데이터`에 회차를 남깁니다. 상세 기록을 지원하는 듀얼 후륜 펌웨어는 원시 엔코더·출력·조향·정지 시각을 수동 조종의 조회 응답 또는 라이다 속도 명령 응답에 담습니다. `python -m vehicle.drive_data analyze "주행 데이터/회차폴더"`로 속도·정지거리를 요약하고, 외부 거리 기준을 추가해 보정 후보를 계산합니다. Pi에서 완료된 회차는 노트북 조종기가 수거합니다. [기록·분석·재생 안내](vehicle/drive_data/guide.ko.md)

## 개발 기록과 참고 자료

- [개발·실물 검증 기록](docs/development-log.ko.md)
- [Uno USB 시리얼 제어](reference/Uno_Single_Rear_Motor/README.md)
- [Nano Wi-Fi 진단 스케치](reference/springmaru_poweron_nano33_iot/README.md)

앞바퀴 조향은 `python -m vehicle.nano` 시작 메뉴 또는 `--steering servo|dynamixel` 옵션으로 선택합니다. 중앙 앞빔에는 ROBOTIS DYNAMIXEL XM430-W210-T를 사용할 예정이며, 장착 후 직진 위치와 좌우 이동 한계를 등록해야 합니다. [조향 설정](hardware/components/steering.ko.md)
