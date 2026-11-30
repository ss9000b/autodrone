# AutoDrone 실기체 (라즈베리파이 4) 배포 및 비행 가이드

## 1. 하드웨어 및 센서 구성 요약
* **기체 프레임**: F330 (330mm 쿼드콥터)
* **비행 제어기 (FCU)**: Pixhawk 6C Mini (PX4 Autopilot v1.15.x)
  - 연결 (권장): Pixhawk **TELEM 2** ↔ 라즈베리파이 4 UART(`/dev/ttyAMA0`) 또는 USB-to-TTL(`/dev/ttyUSB0`)
    - *(USB Type-C `/dev/ttyACM0` 직결 시 PX4 기본값이 MAVLink이므로 SD카드 `/etc/extras.txt`에 `uxrce_dds_client start -t serial -d /dev/ttyACM0 -b 921600` 설정 필요)*
  - PX4 기본 파라미터 (QGroundControl):
    - `UXRCE_DDS_CFG = 102` (TELEM 2 사용 시; `SER_TEL2_BAUD = 921600`, `MAV_1_CONFIG = 0`)
    - `UXRCE_DDS_DOM_ID = 13` (라파/기지국 `ROS_DOMAIN_ID=13`과 일치 필수)
    - `COM_OBL_RC_ACT = 4` (Land) 또는 `5` (Hold) (`COM_OF_LOSS_T = 1.0`)
  - **실내(GPS 미사용) VIO 파라미터** (QGroundControl에서 설정):
    - `EKF2_EV_CTRL = 15` (External Vision 위치/속도/Yaw 융합 활성화)
    - `EKF2_GPS_CTRL = 0` (실내 비행 시 GPS 대기 비활성화)
    - `EKF2_HGT_REF = 3` (고도 기준을 Vision으로 설정; 드리프트 시 `0` Baro 테스트)
* **카메라 & IMU**: Intel RealSense D435i (라즈베리파이 4 파란색 USB 3.0 포트 직결)
  - **장착 각도**: 기체 전방 `10cm`, **수평 `0°` 장착** (전방 위/아래 시야 확보)
  - **D435i 내장 IMU + RGB-D VIO**: `imu_filter_madgwick` + `rtabmap_odom (rgbd_odometry)` &rarr; [`vio_to_px4.py`](../px4_ros2_ws/src/drone_control/drone_control/vio_to_px4.py)가 `/fmu/in/vehicle_visual_odometry`로 PX4 EKF2에 공급
  - **CPU 부하가 커서 에러/지연이 날 경우**: `enable_vio:=false`로 끄고 야외 M9N GPS 모드로 전환 가능
* **컴패니언 컴퓨터**: Raspberry Pi 4 Model B (Ubuntu 22.04 64-bit + ROS 2 Humble)

---

## 2. 배포 및 실행 절차 (3단계)

### 1단계: 라즈베리파이로 압축 파일 전송
노트북에서 생성된 배포 압축 파일(`drone_pi_deploy.tar.gz`)을 라즈베리파이 홈 디렉터리로 복사합니다:
```bash
# Wi-Fi SSH 전송 시:
bash pack_for_pi.sh
scp drone_pi_deploy.tar.gz <pi-user>@<pi-ip>:~/
```

### 2단계: 라즈베리파이에서 환경 설정 및 빌드 (최초 1회)
라즈베리파이 터미널에서 실행:
```bash
tar -xzvf drone_pi_deploy.tar.gz
cd autodrone
bash setup_pi.sh
echo "export ROS_DOMAIN_ID=13" >> ~/.bashrc
source ~/.bashrc
```
* RealSense 드라이버, `rtabmap_odom`/`rtabmap_slam`, `imu_filter_madgwick`, dialout 권한, ARM64 전용 `MicroXRCEAgent` 및 `px4_ros2_ws`를 자동 설치·빌드합니다.

### 3단계: 비행 및 기지국 3D 매핑 시각화

1. **드론 (라즈베리파이 4)**:
   ```bash
   source ~/.bashrc
   bash run_real.sh /dev/ttyUSB0 921600 interactive
   ```
   * 조종기 스위치로 Arm + Offboard 전환 시 1.5m 이륙 후 360도 회전하며 주변 3D/2D 지도를 작성합니다.
   * 라즈베리파이 CPU 부하로 VIO를 끄고 테스트하려면:
     ```bash
     ros2 launch drone_control real_drone.launch.py enable_vio:=false
     ```
   * (선택) 루프클로저 포함 RTAB-Map 3D SLAM(`/cloud_map`)까지 켜려면 `enable_rtabmap_slam:=true`를 추가하세요.

2. **기지국 (노트북, 같은 Wi-Fi)**:
   ```bash
   source setup_env.sh
   ros2 launch drone_control gcs_view.launch.py
   ```
   * RViz2에서 **3D 누적 점군(`/drone/obstacle_map`, 파랑)**, **실시간 장애물(`/drone/obstacle_points`, 주황)**, **2D 점유 격자 지도(`/map`)**를 모두 확인할 수 있습니다.
   * RViz2 상단 **`2D Goal Pose`** 버튼을 누르고 지도 위 목적지를 클릭하면 A* 최단 경로가 생성되고 드론이 자율 비행합니다.

---

## 3. 상단(천장) 사각지대 소프트웨어 안전장치
* [`offboard_depth.py`](../px4_ros2_ws/src/drone_control/drone_control/offboard_depth.py)는 **최대 상승 고도(`max_altitude:=2.5m`)**를 제한합니다.
* 전진 중 카메라 화각 내에 한 번이라도 잡힌 **상단 장애물(천장/처마/들보 등)의 높이를 3D 격자(`overhead_cells`)에 기억**해 두었다가, 해당 구역 아래에서는 장애물 아래 `ceiling_clearance(0.7m)` 이상으로 상승하지 못하도록 목표 고도를 자동 제한합니다.
* *참고*: D435i 수직 시야(`±29°`) 특성상 기체 바로 머리 위는 근거리 사각지대이므로, 추후 상하 3D 회피까지 확장할 때는 기체 상단에 1D ToF/라이다 센서 추가를 권장합니다.

---

## 4. 주요 스크립트 및 소스 위치
* [`run_real.sh`](../run_real.sh): 라즈베리파이 실행 셸 스크립트
* [`setup_pi.sh`](../setup_pi.sh): 라즈베리파이 초기화 및 네이티브 빌드 스크립트
* [`pack_for_pi.sh`](../pack_for_pi.sh): 코드 수정 후 라즈베리파이용 배포 압축 생성기
* [`real_drone.launch.py`](../px4_ros2_ws/src/drone_control/launch/real_drone.launch.py): 실기체(D435i IMU + VIO + 3D 매핑) 통합 런치
* [`vio_to_px4.py`](../px4_ros2_ws/src/drone_control/drone_control/vio_to_px4.py): D435i VIO(`/odom`) → PX4(`/fmu/in/vehicle_visual_odometry`) 변환 브리지
* [`offboard_depth.py`](../px4_ros2_ws/src/drone_control/drone_control/offboard_depth.py): 3D 점군 매핑(`/drone/obstacle_map`) + 2D 점유 격자/A* + 상단 장애물 안전장치 노드
* [`drone.rviz`](../px4_ros2_ws/src/drone_control/rviz/drone.rviz): 3D 점군·점유 지도 표시 및 2D Goal Pose 설정
