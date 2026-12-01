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
`labacon_launch/morai_bridge.py`의 노드가 MORAI와 이 워크스페이스를 연결합니다.

| 노드 | 역할 |
|---|---|
| `morai_sim_setup` | MORAI에 "ROS 2로 켤 토픽"(`config/morai_sim_ros2_config.json`)을 보내고 유지 |
| `morai_ego_odom` | 차량 상태(`/Ego_topic`, **km/h**) → `/odometry/filtered`(**m/s**) + TF `map→base_footprint` |
| `morai_cmd_bridge` | `/cmd_vel`(m/s) → MORAI `/ctrl_cmd`(**km/h**, 조향각), 속도·조향 상한 적용 |
| `morai_camera_adapter` | 압축 이미지 → `/camera/*/image_raw` + `camera_info` |
| `morai_cloud_to_base` | 라이다 점군(센서 좌표) → `/lidar/points`(`base_link` 좌표) |

### 1. 센서/네트워크 프리셋 설치 (최초 1회)

프리셋을 MORAI 런처 설정 폴더에 복사하세요. (버전 폴더 `24.R2.H2`는 설치된 시뮬레이터 버전에 맞게)

```bash
S=~/MoraiLauncher_Lin/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile
cp src/labacon_launch/config/morai/SensorInfo_WeGo_ERP42.json  $S/Sensor/24.R2.H2/
cp src/labacon_launch/config/morai/NetworkInfo_WeGo_ERP42.json $S/Network/24.R2.H2/
```

| 센서 | ID | 위치 (MORAI 좌표, x 앞 / y 오른쪽+ / z 지면 기준) | 설정 |
|---|---|---|---|
| 카메라 좌 | 1 | x 0.40, y −0.09, z 1.00, yaw 330° | 640x480, FOV 90°, ROS 2 |
| 카메라 중앙 | 3 | x 0.40, y 0, z 1.00, yaw 0° | 〃 |
| 카메라 우 | 4 | x 0.40, y +0.17, z 1.00, yaw 30° | 〃 |
| 3D 라이다 | 2 | x 0.68, y 0, z 0.40 | ROS 2 |

- **모든 센서의 통신 방식(`commType`)은 3(ROS 2)이어야 합니다.** 1(rosbridge websocket)이면 ROS 2 토픽이 안 나오고 `WebSocket closed` 오류가 쌓입니다.
- 센서 위치를 바꾸면 프리셋을 수정하고 `python3 tools/gen_morai_sim_calib.py` 를 실행해 `urdf/TF_sim.xacro` 와 `calibration_data/config_sim/` 을 다시 만든 뒤, 프리셋을 MORAI 에 다시 복사하세요.

### 2. 실행 순서 (터미널마다 ROS 환경을 source)

```bash
# 1) MORAI 런처 실행 → 로그인 → 시뮬레이터 실행 → 맵(예: V_IND_WeGo_Lab) + 차량 WeGo ERP42 선택 → Start
#    차량(Ego-0)이 화면에 보일 때까지 진행한다.
cd ~/MoraiLauncher_Lin/MoraiLauncher_Lin && ./MoraiLauncher_Lin.x86_64

# 2) MORAI <-> ROS 2 브릿지 (계속 켜 둠)
source /opt/ros/humble/setup.bash
cd ~/MORAI-Example-ROS2 && source install/setup.bash
./release/morai_ros2_bridge_humble

# 3) labacon 파이프라인 (morai_msgs 가 있는 ~/autonomous_ws 를 함께 source)
source /opt/ros/humble/setup.bash
source ~/autonomous_ws/install/setup.bash
source ~/labacon_ws/install/setup.bash
ros2 launch labacon_launch morai_launch.py
```

- **순서가 중요합니다: 시뮬레이터에 차량이 뜬 뒤 → 브릿지 → launch.** `morai_sim_setup` 이 MORAI 에 토픽 설정을 보내는데, 시뮬레이터가 꺼져 있을 때 보낸 설정은 전달되지 않습니다. 시뮬레이터를 다시 켰다면 `ros2 launch` 를 다시 실행하세요.
- 확인: `ros2 topic list` 에 `/Ego_topic`, `/camera/*/image_jpeg/compressed`, `/lidar3D` 가 보이고 `ros2 topic hz` 로 데이터가 들어오는지 봅니다.

### 3. 주의

- 캘리브레이션은 시뮬레이션 전용 `calibration_data/config_sim/`(위 프리셋의 센서 위치/FOV로 계산)을 씁니다.
- 속도 단위: MORAI는 km/h, 이 파이프라인은 m/s입니다. 변환은 브릿지에서만 합니다.
- 시뮬레이션에는 EKF가 없어서 콘 좌표를 `odom`이 아니라 `map` 프레임으로 변환합니다.
- 조향이 반대로 움직이면 `steer_sign:=-1.0`, 라이다 좌우가 반대면 `morai_cloud_to_base`의 `flip_y`를 켜세요.
- **RTX 50 시리즈에서 시뮬레이터가 Vulkan 렌더링 중 충돌**하면 `Simulator.x86_64` 를 래퍼로 감싸 `-force-vulkan -force-gfx-direct`(단일 스레드 렌더링)로 실행하세요. OpenGL(`-force-glcore`)은 충돌은 없지만 **카메라 센서가 동작하지 않습니다**(`Failed to read GPU texture`).

### 4. 콘이 없는 맵: 벽 회피 데모

콘이 없으면 `morai_launch.py` 의 경로 계획이 경로를 만들지 못해 차가 움직이지 않습니다.
라이다만으로 벽을 피해 저속으로 돌아다니게 하는 데모가 따로 있습니다 (`wall_avoid` 노드).

```bash
ros2 launch labacon_launch morai_avoid_launch.py
# 인자: max_speed:=1.5 (m/s)  stop_distance:=0.8 (m)  max_speed_kmh:=7.0  steer_sign:=1.0
```

- 차가 **스스로 전진**합니다(W 키 불필요). 앞이 막히면 속도를 줄이고, `stop_distance` 안이면 정지합니다.
- 정지 후 후진은 하지 않으므로 벽을 정면으로 마주 보고 서면 그대로 멈춥니다(키보드로 빼 주세요).
- 처음 실행할 때 벽 쪽으로 꺾으면 `steer_sign:=-1.0` 으로 다시 실행하세요.
- 시뮬레이션 전용 데모이며 안전 장치가 아닙니다. 콘이 있는 맵에서는 `morai_launch.py` 를 쓰세요(둘을 동시에 켜지 마세요).

> Gazebo용 `simulation_launch.py`, `attach_to_gazebo.launch.py`는 `gazebo_ros`가 설치되어 있어야 합니다.

## 개발 메모

- 모델 파일(`best.pt`)은 `src/cone_perception/data/`, `src/yolo/models/`에 있습니다.
- 빌드 산출물은 `.gitignore`로 제외되어 있으므로 `src/` 안에 `build/`, `install/`이 생겨도 커밋되지 않습니다.
