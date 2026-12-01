# labacon_ws

라바콘(교통 콘) 인식 + 위치 추정 + 경로 계획/제어로 ERP42 차량을 자율주행시키는 ROS 2 워크스페이스.

- ROS 2 Humble / Ubuntu 22.04 / Python 3.10
- 센서: Velodyne 라이다, 카메라(좌/우/중앙), EBIMU(IMU), u-blox GPS
- 차량: ERP42

## 패키지 구성 (`src/`)

| 패키지 | 역할 |
|---|---|
| `cone_perception` | 카메라·라이다 융합으로 콘 위치 추정, 중앙 경로(`/global_path`) 생성 |
| `cone_perception_cpp` | 라이다 클러스터링·카메라 융합 노드의 C++ 구현 |
| `yolo`, `yolo_msg` | YOLO 콘 검출 노드와 메시지 정의 |
| `velodyne` | Velodyne 라이다 드라이버 |
| `ebimu_pkg` | EBIMU IMU 드라이버 |
| `ublox_dgnss` | u-blox GPS 드라이버 |
| `localization` | EKF 기반 위치 추정 (`config/ekf_local.yaml`) |
| `controller_pkg` | 경로 추종 제어 (MPC, CPU/CUDA 솔버) |
| `erp42_driver` | ERP42 차량 구동 |
| `labacon_launch` | 전체 노드를 실행하는 launch 파일 모음 |
| `calibration_data` | 카메라-라이다 캘리브레이션 데이터 |
| `tf_transformations` | tf 변환 유틸리티 (`transforms3d` 필요) |

## 설치

```bash
git clone <저장소 주소> labacon_ws
cd labacon_ws

# 파이썬 가상환경 (ROS 패키지를 같이 쓰므로 system-site-packages 필요)
python3 -m venv venv --system-site-packages
source venv/bin/activate
pip install -r requirements.txt

# ROS 의존성
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# 빌드
colcon build --symlink-install
```

> `venv/`, `build/`, `install/`, `log/`는 git에 올라가지 않습니다. 각자 위 순서로 만들어 주세요.

## 실행

```bash
cd ~/labacon_ws
source venv/bin/activate
source install/setup.bash

export NTRIP_USERNAME=<ID>      # RTK 보정(NTRIP) 계정
export NTRIP_PASSWORD=<비밀번호>

PYTHONWARNINGS=ignore ros2 launch labacon_launch labacon_launch.py
```

- 실제 센서(Velodyne, 카메라, EBIMU, GPS)와 ERP42가 연결되어 있어야 하며, **ERP42 구동 노드가 함께 실행되므로 차량 주변을 확인한 뒤 실행하세요.**
- 사용 가능한 launch 인자는 `ros2 launch labacon_launch labacon_launch.py --show-args`로 확인합니다. (`host`, `port`, `mountpoint`, `username`, `password` 등 NTRIP 설정)
- 시뮬레이션용은 `simulation_launch.py`, `attach_to_gazebo.launch.py`인데, 현재 존재하지 않는 `yolov5_cone_detector`를 참조하고 있어 동작하지 않습니다.

## MORAI 시뮬레이션

MORAI 시뮬레이터에서 같은 인식·계획·제어 파이프라인을 돌립니다. 실제 하드웨어와 EKF는 빼고,
`labacon_launch/morai_bridge.py`의 브릿지 노드가 MORAI와 이 워크스페이스를 연결합니다.

| 노드 | 변환 |
|---|---|
| `morai_ego_odom` | MORAI 차량 상태(`/Ego_topic`, **km/h**) → `/odometry/filtered`(**m/s**) + TF `map→base_footprint` |
| `morai_cmd_bridge` | `/cmd_vel`(m/s, yaw rate) → MORAI `/ctrl_cmd`(**km/h**, 조향각 rad), 속도·조향 상한 적용 |
| `morai_camera_adapter` | MORAI 압축 이미지 → `/camera/*/image_raw` + `camera_info`(캘리브레이션 파일 사용) |

실행 순서 (터미널마다 ROS 환경을 source 해야 합니다):

```bash
# 1) MORAI 실행 후 로그인, 시나리오/맵 불러오기, 센서 설정 (아래 '센서 설정' 참고)
cd ~/MoraiLauncher_Lin/MoraiLauncher_Lin && ./MoraiLauncher_Lin.x86_64

# 2) MORAI <-> ROS 2 브릿지 (MORAI 프로그램 쪽 ROS2 연결 설정은 MORAI 매뉴얼 참고)
source /opt/ros/humble/setup.bash
cd ~/MORAI-Example-ROS2 && source install/setup.bash
./release/morai_ros2_bridge_humble/morai_ros2_bridge_humble

# 3) labacon 파이프라인 (morai_msgs 가 있는 ~/autonomous_ws 를 함께 source)
source /opt/ros/humble/setup.bash
source ~/autonomous_ws/install/setup.bash
source ~/labacon_ws/install/setup.bash
ros2 launch labacon_launch morai_launch.py
```

**센서 설정** — MORAI 센서 설정의 토픽 이름이 `morai_launch.py` 인자 기본값과 다르면 인자로 넘기세요.

| launch 인자 | 기본값 |
|---|---|
| `ego_topic` | `/Ego_topic` |
| `left_compressed` / `center_compressed` / `right_compressed` | `/camera/{left,center,right}/image_jpeg/compressed` |
| `lidar_topic` | `/lidar/points` |
| `max_speed_kmh` | `10.0` (MORAI로 보내는 속도 상한) |
| `steer_sign` | `1.0` (조향이 반대로 움직이면 `-1.0`) |

- 카메라 3대(좌/중앙/우, 640x480)와 라이다(PointCloud2)를 MORAI 차량에 달아야 하고, 장착 위치는 `labacon_launch/urdf/TF.xacro`와 같아야 합니다.
- 속도 단위: MORAI는 km/h, 이 파이프라인은 m/s입니다. 변환은 브릿지에서만 합니다.
- 시뮬레이션에는 EKF가 없어서 콘 좌표를 `odom`이 아니라 `map` 프레임으로 변환합니다.

> Gazebo용 `simulation_launch.py`, `attach_to_gazebo.launch.py`는 `gazebo_ros`가 설치되어 있어야 합니다.

## 개발 메모

- 모델 파일(`best.pt`)은 `src/cone_perception/data/`, `src/yolo/models/`에 있습니다.
- 빌드 산출물은 `.gitignore`로 제외되어 있으므로 `src/` 안에 `build/`, `install/`이 생겨도 커밋되지 않습니다.
