[L298N 배선·설치·속도 보정 상세](rear-l298n.ko.md)

# PowerOn Pi 통합 프로젝트

**차량에서 실행하는 코드**는 [vehicle.pi](../../vehicle/pi), **노트북에서 실행하는 코드**는 [vehicle.remote](../../vehicle/remote)에 있습니다. 차량의 주행 결정을 Pi에서 실행하고, PC는 SSH 터널로 제어합니다.

저장소 루트에서 `python -m vehicle`을 실행하면 Pi 조종기가 시작됩니다. `python -m vehicle status`처럼 PC 조종 명령을 직접 넘길 수도 있습니다. 기존 Nano 조종기의 실행 모듈은 `vehicle.nano`입니다.

| 자료 | 파일 |
| --- | --- |
| 전원·기구·핀 설계 | [하드웨어 구조와 검증 순서](architecture.ko.md) |
| 조향과 GPIO 상세 | [앞빔 조립, 40핀 헤더 방향, ADS1115·IR 배선](steering-gpio.ko.md) |
| 후륜 드라이버 핀 상세 | [L298N 신호별 모터·엔코더 연결](rear-driver-pinout.svg) · [고해상도 PNG](../../output/PowerOn-L298N-pinout.ko.png) |
| 후륜 배선·설치·보정 | [L298N GPIO 연결과 속도 제어](rear-l298n.ko.md) |
| 배선용 그림 | [시스템](system.svg) · [후륜/엔코더](rear-wiring.svg) · [다이나믹셀/IR](steering-ir.svg) |
| 인쇄용 조립 안내 | [PDF](../../output/pdf/PowerOn-Pi-assembly.ko.pdf) · [편집용 HTML](assembly.ko.html) |
| 설치 파일 | [TOML 예제](../../vehicle/pi/vehicle.example.toml) · [systemd unit](../../vehicle/pi/poweron-pi.service) |

## 개발 컴퓨터에서 먼저 실행

Python 3.11 이상을 사용합니다. Pi와 PC 프로그램에 같은 무작위 토큰을 넣습니다. 토큰은 저장소와 로그에 넣지 않습니다.

```sh
export POWERON_PI_TOKEN="$(python -c 'import secrets; print(secrets.token_hex(24))')"
python -m vehicle.pi --mock
```

같은 토큰을 설정한 다른 터미널에서 실행합니다.

```sh
python -m vehicle.remote status
python -m vehicle.remote pulse --speed 0.06 --seconds 0.25
python -m vehicle.remote stop
```

## 차량 Pi

1. Raspberry Pi OS에서 Python 3.11 이상을 확인하고 저장소를 복사합니다. 서비스 사용자는 USB 시리얼 장치를 여는 `dialout` 그룹 권한이 필요합니다.
2. `python3 -m venv .venv`와 `.venv/bin/pip install -r vehicle/pi/requirements.txt`로 Pi 전용 장치 라이브러리를 준비합니다. `venv` 모듈이 없으면 `python3-venv` 패키지를 설치합니다.
3. 모터 정격과 회생 대응을 확인한 뒤 하드웨어 도면에 따라 배선합니다. `ls -l /dev/serial/by-id/`에서 장치별 경로를 확인합니다. 일련번호로 구분되지 않는 장치는 물리 USB 포트를 고정하고 `/dev/serial/by-path/`로 구분합니다.
4. 예제 TOML을 시스템 설정 위치에 복사하고 실제 포트를 설정합니다. `commissioned=false` 상태로 시작합니다.
5. 모터 입력선을 분리하고 조향 토크와 기존 서비스를 끈 상태에서 통신을 확인합니다. pigpiod를 로컬로 실행하고 L298N 로직 전원을 공급합니다. ENA/ENB 점퍼를 제거한 상태에서 GPIO 출력과 엔코더 카운트를 확인합니다.

```sh
.venv/bin/python -m vehicle.pi --probe --config /etc/poweron/vehicle.toml
```

`--probe`는 GPIO 연결과 엔코더 카운트, 다이나믹셀의 현재 틱·장치 위치 한계, LiDAR의 펌웨어 정보와 선택형 IR 전압을 조회합니다. `communications_ok`는 조회 결과이며 실제 선 배열과 단절 후 정지는 아래 현장 시험에서 확인합니다. 조회 후 `POWERON_PI_TOKEN`을 설정하고 `.venv/bin/python -m vehicle.pi --hardware --config /etc/poweron/vehicle.toml`로 서비스를 시작합니다.

상주 서비스는 저장소와 가상환경을 `/opt/poweron`에 두고, 시스템 사용자 `poweron`이 `/etc/poweron/vehicle.toml`을 읽을 수 있게 설정합니다. `/etc/poweron/service.env`는 root 소유 권한 0600으로 두고 `POWERON_PI_TOKEN=토큰값`을 넣습니다. 예제 unit은 loopback 포트 8766에서 수신하고 `/var/lib/poweron`에 기록합니다.

```sh
sudo install -m 0644 vehicle/pi/poweron-pi.service /etc/systemd/system/poweron-pi.service
sudo systemctl daemon-reload
sudo systemctl enable --now poweron-pi.service
sudo journalctl -u poweron-pi.service -n 30
```

## 로컬 PC에서 연결하고 측정

### Alpine 부팅 USB를 쓰는 Pi에 다른 컴퓨터 등록

새 컴퓨터에서 SSH 키를 만들고 공개키 파일(`poweron_pi_ed25519.pub`)만 이 Mac으로 옮깁니다. 이미 사용할 Ed25519 키가 있으면 그 공개키를 그대로 쓸 수 있습니다.

```sh
ssh-keygen -t ed25519 -f ~/.ssh/poweron_pi_ed25519
```

Pi가 켜져 있을 때 이 Mac에서 저장소 루트의 등록 스크립트를 실행합니다. 기존 키를 유지하며 새 키를 실행 중인 Pi와 부팅 USB 양쪽에 저장합니다. 등록한 키에는 Pi의 `root` 로그인 권한이 생깁니다.

```sh
sh docs/pi-migration/add-alpine-ssh-key.sh /path/to/new-computer.pub
```

새 컴퓨터를 `poweron` Wi-Fi에 연결한 후 접속합니다. 첫 접속에 표시되는 ED25519 호스트 키 지문을 이 Mac에서 `ssh-keygen -lf ~/.ssh/poweron_pi_known_hosts`로 확인한 값과 대조합니다.

```sh
ssh -i ~/.ssh/poweron_pi_ed25519 -o IdentitiesOnly=yes root@poweron-pi.local
```

### SSH 터널로 차량 제어

별도 셸에서 기존 Pi 계정으로 SSH 터널을 엽니다.

```sh
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8766:127.0.0.1:8766 사용자@Pi호스트
```

PC는 Python 표준 라이브러리만 사용합니다. 동일한 토큰을 터미널 환경에 넣고 다음을 실행합니다.

```sh
python -m vehicle.remote status
python -m vehicle.remote calibrate-steering
python -m vehicle.remote calibrate-rear --distance 0.60
```

`0.60`은 실제 앞으로 민 거리입니다. 보정 결과를 Pi TOML에 입력하고 [L298N 속도 보정·차단 시험](rear-l298n.ko.md#실행과-보정)을 마친 뒤 `commissioned=true`로 전환합니다.

`manual`의 W/S는 짧은 전진/후진 요청이며, A/D는 조향, C는 직진, Space/X/Q는 정지입니다. 수동·자율 모두 한 연결이 제어권을 갖습니다. 자율주행은 PC의 첫 연결 확인을 받은 뒤 센서 데이터를 처리합니다. 모드를 전환하면 이전 센서 작업이 닫힐 때까지 기다립니다. PC 연결과 센서 주행 명령에는 각각 유효시간이 있습니다. 통신이 다시 살아나도 정지한 구동을 자동 재개하지 않습니다.

## 선택형 IR과 주행 기록

- IR을 장착했다면 Pi의 I²C를 활성화하고 `i2c` 그룹이 `/dev/i2c-1`에 접근할 수 있게 합니다. 상주 서비스에는 `sudo systemctl edit poweron-pi.service`로 `[Service]` 아래 `SupplementaryGroups=i2c`를 추가합니다.
- Pi에서 `g++ -std=c++11 -O2 -shared -fPIC vehicle/pi/ir_bridge.cpp -o vehicle/pi/poweron-ir.so`로 제어 모듈을 빌드하고 `[ir].library`에 절대 경로를 입력합니다. `ir_enabled=true`로 시작하면 `status`의 `ir_sample`에 각 센서의 전압이 표시됩니다. 센서별로 거리와 전압을 재서 `left_curve`, `front_curve`, `right_curve`에 `[거리_mm, 센서_Vo_V]` 쌍을 입력합니다. 거리는 오름차순, 전압은 내림차순입니다. 세 곡선, 통로 폭·센서 오프셋, 전방 정지 기준을 검증한 뒤 `python -m vehicle.remote auto --sensor ir --seconds 8`로 시험합니다.
- `--data-dir`을 주면 Pi가 차륜 카운트, 목표 속도, 다이나믹셀 위치, 정지 응답, LiDAR 판단과 스캔을 회차별로 저장합니다. 종료된 회차를 PC로 복사한 뒤 `python -m vehicle.drive_data analyze <회차 폴더> --csv pi-samples.csv`로 확인합니다. 정지 기록에는 GPIO 명령 응답과 엔코더로 추정한 정지 거리가 각각 표시됩니다.

## 소프트웨어 검증

Pi용 Python 의존성과 C++ 컴파일러를 준비한 macOS 또는 Linux에서 프로젝트 루트 기준으로 실행합니다.

```sh
python tests/run_all.py
python -m vehicle.pi.tests.virtual_acceptance
```

통합 시험은 하드웨어용 L298N 드라이버와 Pi 제어 루프, HTTP 서버 및 PC 클라이언트를 연결합니다. L298N은 가상 GPIO/PWM과 quadrature 입력으로 검증합니다. 수동 시험에는 모의 조향을 쓰며, 센서 통합 시험에는 DYNAMIXEL SDK와 LiDAR 시리얼 파서를 가상 시리얼 장치에 연결하고 ADS1115 가상 버스와 실제 IR C++ 제어기를 사용합니다.

| 검증 대상 | 시나리오 |
| --- | --- |
| Pi 장치 점검·보정 | 구동 없는 장치 조회, 보정 전 구동 잠금, 직진·좌우 조향 틱과 양쪽 엔코더 환산값 |
| PC 수동 구동 | 인증, 중복 조종권 거부, 조향 범위, 전후진, PC 펄스 명령, 직접 정지, 제어 연결 만료 |
| 자율주행 가상 통합 시험 | LiDAR 시리얼 단절·전방 관측 손실, IR 전방 근접·I²C 단절에서 PWM 해제, 새 요청 없는 재출발 방지 |
| GPIO·종료 | 속도 피드백, 전후진·포화, 명령 만료, 엔코더 진행 누락, GPIO 오류·정상 종료의 PWM 해제 |

실물에서 측정할 값은 아래 현장 확인에 남깁니다.

## 현장 확인 기록

- [ ] 장착 모터 라벨, 전압·커넥터와 좌우 A/B 출력 확인
- [ ] U2D2 및 전원 허브 실물 식별. 후륜을 분리하고 XM430 위치 응답과 세 틱 확인
- [ ] 엔코더 보정, 속도 루프, 정지 버튼과 GPIO 출력 해제 확인
- [ ] 향후 IR 센서 장착 시 실제 전압 범위와 보정 검증
- [ ] 최종 Pi에서 Wi-Fi 단절·Pi 종료·센서 단절을 확인한 뒤 저속 주행 검증
