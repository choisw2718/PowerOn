# L298N GPIO 안내 위치

Pi 후륜의 기본 구성은 L298N입니다. 이전 검토안의 핀 배정 대신 **[현재 핀 배선·설치·보정](rear-l298n.ko.md)**과 `vehicle/pi/vehicle.example.toml`을 사용합니다. PWM은 pigpio 데몬이 생성하므로 별도 `pwm-2chan` 오버레이를 추가하지 않습니다.

[신호별 배선도](rear-driver-pinout.svg) · [ST L298 데이터시트](https://www.st.com/resource/en/datasheet/l298.pdf)
