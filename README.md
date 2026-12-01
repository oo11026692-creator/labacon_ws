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

PYTHONWARNINGS=ignore ros2 launch labacon_launch labacon_launch.py \
    yolov5_device:=cuda:0 \
    yolov5_confidence:=0.25
```

| launch 인자 | 기본값 | 설명 |
|---|---|---|
| `yolov5_device` | `cuda:0` | 추론 장치 (`cpu` 가능) |
| `yolov5_confidence` | 파일마다 다름 | 검출 신뢰도 임계값 |

## 개발 메모

- 모델 파일(`best.pt`)은 `src/cone_perception/data/`, `src/yolo/models/`에 있습니다.
- 빌드 산출물은 `.gitignore`로 제외되어 있으므로 `src/` 안에 `build/`, `install/`이 생겨도 커밋되지 않습니다.
