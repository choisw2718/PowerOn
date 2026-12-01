# RoboClaw USB를 사용할 수 없을 때의 UART 배선

Raspberry Pi 4 Model B와 **TTL Packet Serial을 지원하는 RoboClaw 2x7A** 기준입니다. 후륜 모터, 엔코더와 주 전원은 [기존 후륜 핀 배선도](rear-driver-pinout.svg)에 맞추고, 통신선만 아래와 같이 연결합니다. 실물의 모델명과 `S1`·`S2` 헤더가 맞는지 먼저 확인합니다.

## Pi GPIO와 RoboClaw 핀 연결

Pi와 RoboClaw 전원을 끄고 배선합니다. 아래 왼쪽 숫자는 **Pi 헤더의 물리 핀 번호**입니다.

| Pi 4B 물리 핀 | Pi 신호 | 연결 | RoboClaw 핀 |
| --- | --- | --- | --- |
| **8번** | GPIO14 · TXD | → | **S1 신호핀 · RX** |
| **10번** | GPIO15 · RXD | ← | **S2 신호핀 · TX** |
| **9번** | GND | ↔ | **S1 GND** |

RoboClaw의 S1·S2 3핀 헤더에서 **기판 가장자리 쪽이 신호**, **가운데가 5 V**, **기판 안쪽이 GND**입니다. 신호 두 가닥과 접지 한 가닥만 연결합니다. 가운데 5 V 핀은 비웁니다. Pi는 USB-C, RoboClaw는 `B+`·`B−`에서 각각 전원을 공급합니다. [제조사 UART 연결표](https://resources.basicmicro.com/packet-serial-with-the-raspberry-pi-3/) · [2x7A 핀 도면](https://downloads.basicmicro.com/docs/roboclaw_datasheet_2x7A.pdf#page=5)

## Raspberry Pi OS와 차량 설정

1. Pi에서 `sudo raspi-config` → **Interface Options → Serial Port**를 엽니다. 시리얼 로그인 셸은 **No**, 시리얼 하드웨어는 **Yes**로 선택하고 재부팅합니다. UART에는 차량 통신 데이터만 보내도록 합니다. [Raspberry Pi 시리얼 설정](https://www.raspberrypi.com/documentation/computers/configuration.html#enable-or-disable-serial-port)
2. `ls -l /dev/serial0`으로 포트를 확인합니다. 서비스를 실행하는 계정이 이 포트를 열 수 있어야 합니다. 예제 systemd 서비스에는 `dialout` 그룹이 지정되어 있습니다.
3. 기존 차량 TOML의 `[rear]`에서 아래 세 항목을 맞춥니다. **38400과 128은 예시**이므로 실제 RoboClaw에 저장된 TTL 통신 속도와 주소(128은 `0x80`)를 사용합니다. 기존 좌우 엔코더 보정값과 속도 제한은 유지합니다.

```toml
[rear]
port = "/dev/serial0"
baud = 38400
address = 128
```

4. 후륜 모터 구동선을 분리하고 양쪽 장비를 켭니다. 상주 서비스가 포트를 사용 중이면 종료한 뒤, 저장소 루트에서 `--probe`를 실행합니다. `checks.rear`의 전압과 카운트, Packet Serial 및 **500 ms 통신 만료**가 확인되어야 합니다.

```sh
.venv/bin/python -m vehicle.pi --probe --config /etc/poweron/vehicle.toml
```

보드가 Packet Serial 상태라면 USB를 사용하지 않고 UART로 통신합니다. 이전 모델의 **MODE·SET·LIPO 버튼**으로 모드·주소·baud를 지정할 수 있는 보드도 있습니다. 버튼이 없는 보드는 제조사가 Motion Studio를 설정 경로로 안내하므로, 저장된 설정이 다르고 USB가 고장 난 경우에는 설정 경로를 먼저 확보해야 합니다. 버튼으로 Packet Serial을 선택하는 것과 엔코더 모드·PID·통신 만료를 설정하는 일은 별개입니다. [Basicmicro 버튼 설정 적용 모델](https://resources.basicmicro.com/using-buttons-to-configure-the-roboclaw/) · [Motion Studio 설정](https://resources.basicmicro.com/manual/roboclaw/motion-studio-general-settings/)

첫 구동은 바퀴를 띄우고 물리 전원 차단을 쓸 수 있는 상태에서 합니다. 실제 UART 선이 끊겼을 때 두 후륜 출력이 정지하는지도 확인합니다. `--probe`의 통신 만료 값은 보드에서 읽은 설정입니다.
