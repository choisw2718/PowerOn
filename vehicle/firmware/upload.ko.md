# Nano 33 IoT 펌웨어 업로드

**2026-11-23** 모터 전원을 분리한 상태에서 듀얼 후륜 펌웨어를 업로드했습니다. 부트로더는 **COM11**, 재부팅 후 USB 포트는 **COM6**이었습니다. 플래시 체크섬 검증을 통과했고 USB 엔코더 조회에서 좌우 정지 카운트와 잘못된 A/B 전이 횟수가 모두 0으로 표시됐습니다. [엔코더 연속 확인](dual-rear.ko.md#엔코더-연속-확인)

SHARP GP2Y0A21YK0F 3개를 사용하는 자율주행 초안을 추가했습니다. A0/A1/A2 입력 드라이버를 구현했고 **2026-11-10 COM6 업로드·실제 ADC 응답을 확인했습니다.** 당시 확인한 Nano IP는 **192.168.50.223**이며 DHCP로 바뀔 수 있습니다. 센서 보정 전 실제 자율주행 출력은 비활성 상태이고 실물 주행은 시험하지 않았습니다. [센서 배선·보정](../sensor_monitor/guide.ko.md), 센서 없는 PC 검사와 Nano 가상 거리 미리보기는 [자율주행 안내](../ir_wall_following/guide.ko.md)를 따릅니다. 아래 연결 목록은 2026-10-08 기록입니다.

## 확인된 연결

2026-10-08 실제 PC와 Nano에서 확인했습니다.

- USB: Arduino Nano 33 IoT, **COM6**.
- PC Wi-Fi와 로컬 설정 SSID: **poweron**.
- Nano UDP 검색: **192.168.50.222**, 제어 TCP **5000**, 검색 UDP **5001**.
- TCP `READY`, `STATUS`, `NETWORK`, `STOP` 응답 성공.
- 실행 중 펌웨어: `driver=L298N channel=A`; 정지 상태 `duty_cmd=0.0% duty_applied=0.0% enabled=0`.
- 사용자는 모터 전원을 껐거나 분리했다고 확인했습니다. 이번 확인에서 모터 구동 명령은 보내지 않았습니다. 출력 전압·회전·실물 정지는 측정하지 않았습니다.

IP는 공유기의 주소 배정에 따라 바뀔 수 있습니다. PC 주소 `192.168.50.66` 대신 **Nano 주소**를 사용합니다.

## 업로드가 필요한 경우

코드를 바꿨을 때는 모터 전원을 분리하고 Arduino IDE에서 [PowerOnNano.ino](PowerOnNano/PowerOnNano.ino)를 엽니다. 보드는 **Arduino Nano 33 IoT**, 포트는 현재 USB 연결에서 감지된 포트를 선택합니다. 과거 시험에서는 **COM6**였습니다. 설치된 보드 코어는 Arduino SAMD 1.8.14이며 라이브러리는 Servo, WiFiNINA, Arduino_SpiNINA를 사용합니다. 개인 `wifi_secrets.h`는 스케치 폴더에 둡니다. 새 환경에서는 [공개 예시](PowerOnNano/wifi_secrets.example.h)를 복사해 개인 설정을 입력합니다.

연결이 다시 실패하면 모터 전원을 분리한 채 시리얼 모니터 **115200 baud**를 열고 Nano를 리셋하여 `READY WIFI=... IP=... PORT=5000`의 최신 IP를 확인합니다.

저장소 루트에서 Arduino CLI로 컴파일할 수 있습니다.

차량 파라미터를 수정했다면 먼저 [공용 프로필](../../hardware/README.md)의 Arduino 헤더를 갱신합니다.

```powershell
arduino-cli compile --fqbn arduino:samd:nano_33_iot vehicle/firmware/PowerOnNano
```

## 엔코더 시험용 빌드

모터와 서보 전원을 분리하고 [USB 전용 또는 Wi-Fi 시험 빌드](encoder-test.ko.md#시험용-펌웨어-빌드)를 올립니다. 차량 구동으로 복귀할 때는 위의 일반 스케치를 시험 옵션 없이 다시 빌드해 업로드합니다.

## 별도 USB 전원에서 Wi-Fi 접속

Wi-Fi가 켜진 빌드를 USB로 업로드한 후, PC 쪽 USB 케이블을 분리해 5 V USB 보조배터리나 충전기에 연결합니다. Nano는 전원이 들어오면 `wifi_secrets.h`에 설정된 네트워크에 접속합니다. PC도 같은 로컬 네트워크에 연결하고 저장소 루트에서 `python -m vehicle.nano --encoder-test`로 조회합니다. 자동 검색이 실패하면 `--host <Nano IP>`를 붙입니다. 2026-11-23 PC USB 전원과 보조배터리 전원에서 모두 Nano의 주소는 `192.168.50.222`였습니다.

[현재 차량 배선](wiring.ko.md) · [수동 조종](../manual_control/guide.ko.md)

조향 선택을 지원하는 펌웨어에는 Arduino 라이브러리 관리자에서 ROBOTIS **Dynamixel2Arduino 0.8.2**를 설치한다. CLI 명령은 `arduino-cli lib install Dynamixel2Arduino@0.8.2`이다.
