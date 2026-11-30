# 자율주행 참고 코드

PowerOn의 라이다 기록 재생, 트랙 주행 계획, Arduino 후륜 제어에 활용할 GitHub 원본 코드입니다. 각 폴더에 원본 `LICENSE`를 함께 보관했고, 아래 GitHub 링크는 내려받은 커밋을 가리킵니다.

## PowerOn에서 활용할 수 있는 코드

| 작업 | 로컬 코드 | 적용 방법과 필요한 입력 | GitHub 원본 |
| --- | --- | --- | --- |
| 기록으로 코너 감속 시점 계산 | [calc_head_curv_num.py](trajectory-planning-helpers/trajectory_planning_helpers/calc_head_curv_num.py), [calc_vel_profile.py](trajectory-planning-helpers/trajectory_planning_helpers/calc_vel_profile.py), [calc_ax_profile.py](trajectory-planning-helpers/trajectory_planning_helpers/calc_ax_profile.py) | [기준 경로 CSV](../lidar/autopilot/planning/reference_route.py)의 좌표로 구간별 곡률을 구합니다. 실측 가속·감속 한계와 횡가속도 한계를 넣어 각 지점의 목표 속도를 계산한 뒤 [현재 속도 제어](../lidar/autopilot/motion/speed_control.py)와 비교할 수 있습니다. 장애물과 관측 가능 거리는 현재 계획기가 판단합니다. NumPy가 필요합니다. | [TUMFTM / Trajectory Planning Helpers](https://github.com/TUMFTM/trajectory_planning_helpers/tree/aa950f6045680366b789dbb855db8d59d54b1db5/trajectory_planning_helpers) |
| 라이다로 엔코더 자세 보정 | [icp.py](lidar-slam-2d/src/scan_matching/scan_matching/icp.py), [se2.py](lidar-slam-2d/src/scan_processing/scan_processing/se2.py) | 이전·현재 스캔의 보정된 XY 좌표와 [후륜 엔코더](../lidar/geometry/wheel_odometry.py)에서 추정한 상대 자세를 입력합니다. ICP가 반환하는 변환 방향, 잔차(RMSE), 대응점 비율을 저장해 엔코더만 쓴 결과와 비교합니다. 반복된 벽이나 겹침이 적은 스캔에서는 오정합도 확인해야 합니다. NumPy가 필요합니다. | [FERBIN12 / Point-to-Point ICP](https://github.com/FERBIN12/lidar-slam-scan-matching-ros2/blob/c3adc1c2f0425b68627fa3a8a69fb04aaa06241c/src/scan_matching/scan_matching/icp.py) |
| 여러 스캔을 격자 지도에 누적 | [grid.py](lidar-slam-2d/src/occupancy_mapping/occupancy_mapping/grid.py) | 같은 좌표계의 라이다 원점과 실제 반사점을 넣으면 광선이 통과한 셀과 반사된 셀의 점유 확률을 갱신합니다. 벽 단절이나 사각 구간을 기록에서 확인하는 데 쓸 수 있습니다. NumPy가 필요합니다. | [FERBIN12 / Occupancy Grid](https://github.com/FERBIN12/lidar-slam-scan-matching-ros2/blob/c3adc1c2f0425b68627fa3a8a69fb04aaa06241c/src/occupancy_mapping/occupancy_mapping/grid.py) |
| 라이다 전처리와 회전 중 움직임 보정 | [scan.py](lidar-slam-2d/src/scan_processing/scan_processing/scan.py), [deskew.py](lidar-slam-2d/src/scan_processing/scan_processing/deskew.py) | 격자당 한 점을 남기는 `subsample`로 ICP 입력량을 줄일 수 있습니다. `deskew`의 일정 속도·회전율 보정은 [PowerOn의 광선별 자세 보간](../lidar/geometry/scan_geometry.py)과 비교할 수 있습니다. RPLIDAR 원본은 각 표본의 실제 기록 각도와 시각을 사용합니다. NumPy가 필요합니다. | [FERBIN12 / Scan Processing](https://github.com/FERBIN12/lidar-slam-scan-matching-ros2/tree/c3adc1c2f0425b68627fa3a8a69fb04aaa06241c/src/scan_processing/scan_processing) |
| 후륜 속도 제어 비교 | [QuickPID.cpp](quickpid/src/QuickPID.cpp), [QuickPID.h](quickpid/src/QuickPID.h) | 엔코더 속도와 목표 속도를 입력해 적분 포화 방지 방식과 샘플 주기를 비교할 수 있습니다. [현재 후륜 제어](../vehicle/firmware/PowerOnNano/src/motor/RearSpeedControl.h)는 이미 전압 피드포워드와 적분 포화 방지를 사용하므로, PWM 포화 이후 회복과 목표 속도 응답을 같은 조건에서 비교하는 데 적합합니다. | [Dlloydev / QuickPID 3.1.9](https://github.com/Dlloydev/QuickPID/tree/c3f64fa24bbd6c0ff00ae9ffa08e0bba0890dba0) |

추가한 라이다·경로 모듈은 ROS 없이 합성 입력으로 실행했습니다. 라이다 무효값 제거, 움직임 보정, 알려진 이동·회전 복원, 점유 셀 갱신을 확인했습니다. 속도 계획은 열린 경로의 코너 감속과 시작·종료 속도, 폐곡선의 속도 계산을 확인했습니다. QuickPID는 Nano 33 IoT용 SAMD 헤더와 ARM 컴파일러로 C++ 구문 검사를 통과했습니다. 검증 범위는 오프라인 실행과 구문 검사입니다.

## 벽 추종·장애물 회피·시뮬레이션 참고

| 주제 | 로컬 코드와 읽을 부분 | GitHub 원본 |
| --- | --- | --- |
| 라이다 벽 추종 | [wall_follow_node.py](lidar-wall-follow/wall_follow/scripts/wall_follow_node.py)의 `get_error`는 왼쪽을 향한 두 광선으로 벽까지의 거리와 차체 방향을 추정합니다. `pid_control`은 예상 벽 거리의 오차를 조향각으로 바꿉니다. | [Saibernard / Wall Following](https://github.com/Saibernard/Autonomous-vehicle-wall-following-strategy-f1tenth/blob/66bf8554cdce32068cb53f69a60a6cee8be026d3/wall_follow/scripts/wall_follow_node.py) |
| 라이다 장애물 회피 | [gap_finder.py](lidar-gap-follow/gap_finder.py)의 `disparity_extender`는 인접한 광선의 거리 차이로 장애물 경계를 찾고 차량 폭을 반영합니다. `find_max_gap`은 남은 통과 구간에서 조향 목표를 고릅니다. | [subratpp / Gap Finder](https://github.com/subratpp/f1tenth/blob/4171184e2f0bc9458302315dc4cb5d598c06af16/gap_finder.py) |
| 충돌까지 남은 시간으로 감속 | [safety_node.py](lidar-gap-follow/safety_node.py)는 오도메트리 속도와 라이다 거리로 충돌까지 남은 시간(iTTC)을 계산하고 전방 최소거리와 함께 감속·정지를 결정합니다. | [subratpp / Safety Node](https://github.com/subratpp/f1tenth/blob/4171184e2f0bc9458302315dc4cb5d598c06af16/safety_node.py) |
| 웨이포인트 추종 | [pure_pursuit.py](pythonrobotics/PathTracking/pure_pursuit/pure_pursuit.py)는 속도에 따라 전방 목표점까지의 거리를 바꿉니다. [stanley_control.py](pythonrobotics/PathTracking/stanley_control/stanley_control.py)는 경로 방향 오차와 횡방향 오차를 합쳐 조향각을 구합니다. 두 예제가 쓰는 [angle.py](pythonrobotics/utils/angle.py)도 포함했습니다. | [PythonRobotics / Pure Pursuit](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathTracking/pure_pursuit/pure_pursuit.py), [Stanley](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathTracking/stanley_control/stanley_control.py) |
| 차량·라이다 시뮬레이션 | [laser_models.py](f1tenth-gym/gym/f110_gym/envs/laser_models.py)는 지도에서 라이다 광선을 계산합니다. [dynamic_models.py](f1tenth-gym/gym/f110_gym/envs/dynamic_models.py)는 단일 트랙 차량 모델입니다. [collision_models.py](f1tenth-gym/gym/f110_gym/envs/collision_models.py)와 [base_classes.py](f1tenth-gym/gym/f110_gym/envs/base_classes.py)에서 차체 충돌 검사와 시뮬레이터의 갱신 순서를 볼 수 있습니다. | [F1TENTH Gym / envs](https://github.com/f1tenth/f1tenth_gym/tree/4fdb9c7e6fb7c701290f4dc18377d07c1681724f/gym/f110_gym/envs) |

## PowerOn에서 비교할 지점

- [벽 추종 계획기](../lidar/autopilot/planning/wall_track.py)는 차체가 지나갈 여러 조향 경로를 검사합니다. 두 광선 기반 벽 추종과 Follow the Gap을 비교할 때는 같은 기록에서 벽이 끊기는 코너와 진로가 갈리는 구간의 조향·정지 결정을 보면 됩니다.
- [속도 제어기](../lidar/autopilot/motion/speed_control.py)의 지연·감속도 기반 정지거리와 iTTC의 감속 시점을 비교할 수 있습니다.
- [기준 경로](../lidar/autopilot/planning/reference_route.py)의 웨이포인트에 Pure Pursuit 또는 Stanley를 적용해 볼 때는 차량 자세의 회전 부호, 조향각 단위, 전륜·후륜 중 어느 위치를 기준으로 삼는지 확인합니다.
- [트랙 시뮬레이터](../simulation/track/simulator.py)의 광선 계산과 [네 바퀴 모델](../simulation/track/four_wheel.py)의 응답을 F1TENTH Gym과 비교할 수 있습니다.

## 실행 범위와 라이선스

벽 추종과 장애물 회피 예제는 ROS 2 메시지를 사용합니다. Stanley의 데모에는 상위 저장소의 Cubic Spline 모듈이 필요하고, F1TENTH Gym 전체를 실행하려면 원본 저장소의 패키지와 지도가 필요합니다.

프로젝트 단위 라이선스는 각 폴더의 `LICENSE`에 있습니다. F1TENTH Gym의 `dynamic_models.py`에는 BSD 3-Clause 조건과 저작권 고지가 파일 상단에 들어 있습니다.
