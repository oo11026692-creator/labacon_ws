# morai_ws

MORAI 시뮬레이터: O 키를 누르면 차선을 따라 빠르게 주행, 벽에 닿을 것 같으면 제동, 부딪히면 후진 후 회전.

```
perception/  인지: camera_node(차선 방향 LEFT/RIGHT/STRAIGHT, 갈 수 있는 거리, 정지선, 갈림길에서 열린 방향), lidar_node(있으면 보조)
decision/    판단: key_listener(O, A/W/D), decision_node(방향 비교, DRIVE/CORNER/BRAKE/BACK/TURN/WAIT/CROSS), launch/
control/     제어: control_node(가속/브레이크 페달, 조향, 기어), sim_gateway(시뮬레이터 접속, 9090), morai_setup(ROS 2 토픽 설정)
```

## 빌드
```bash
cd ~/morai_ws
source /opt/ros/humble/setup.bash && source ~/autonomous_ws/install/setup.bash
colcon build --symlink-install
```

## 실행
```bash
# 1) MORAI: 시뮬레이터 실행 → 맵, 차량 WeGo ERP42 → Start
cd ~/MoraiLauncher_Lin/MoraiLauncher_Lin && ./MoraiLauncher_Lin.x86_64
# 2) 차량이 나온 뒤 브릿지 (시뮬레이터를 다시 켜면 브릿지도 다시 켠다)
source /opt/ros/humble/setup.bash && cd ~/MORAI-Example-ROS2 && source install/setup.bash && ./release/morai_ros2_bridge_humble
# 3) 자율주행
source /opt/ros/humble/setup.bash && source ~/autonomous_ws/install/setup.bash && source ~/morai_ws/install/setup.bash
ros2 launch decision drive.launch.py
```
**O**: 시작/정지, **Space**: 정지 (어느 창에서 눌러도 반응).
**갈림길**(가로 정지선) 앞에서 멈추면 **A** 왼쪽 / **W** 직진 / **D** 오른쪽. 길이 없는 방향은 무시하고 터미널에 알려준다.

시뮬레이터 `Edit → Network Settings → Cmd Control`: **ROS**, `127.0.0.1:9090`, `morai_msgs/CtrlCmd`, `/ctrl_cmd`.
접속은 `sim_gateway` 노드가 받는다. `sim_gateway`(= `drive.launch.py`)를 **먼저 켠 뒤** 시뮬레이터에서 차량을 Start 하는 것이 가장 안정적이다.
접속이 끊긴 뒤에는 Disconnect → Connect 로는 다시 붙지 않아 시뮬레이터를 다시 켜야 한다.
`sim_gateway` 를 따로 켜 두면(`ros2 run control sim_gateway`) launch 를 다시 켜도 접속이 유지된다.

## 조정 (decision_node 파라미터)
`speed`(직선 m/s, 기본 5.5 = 20km/h), `curve_speed`, `brake_margin`, `steer_gain`. 조향이 반대면 control_node 의 `steer_sign` 을 -1.0. 최고 속도는 `max_speed`(m/s).

## 시뮬레이터 시험 결과 (V_IND_WeGo_Lab, 2026-12-08)
- 110~130초 주행 × 여러 번: 갈림길 9~10곳(직진/왼쪽/오른쪽) 모두 통과, 모서리는 감속 후 회전, 최고 20.5km/h
- 벽에 닿을 것 같으면 제동, 막혀서 못 움직이면 후진 후 트인 쪽으로 회전 (복구 동작 확인)
- 라이다 토픽은 브릿지에서 나오지 않아 벽 거리는 카메라(아스팔트가 끝나는 지점)로 판단한다

## 국민대 미니 트랙 (kookminminiracetrack) 지도 기반 갈림길 (2026-12-08)
- 맵 전체가 하나의 아스팔트 판이라 카메라만으로는 옆길 유무를 알 수 없어, `decision/track_map.py` 에 격자 교차로 지도를 넣었다.
  (세로길 x=0.6/6.4/11.8/18.9, 가로길 y=-4.8/0/4.7, MORAI 월드 좌표)
- 앞 교차로에서 1.7m 전에 서고, 열린 방향만 A/W/D 로 받는다. 길이 하나뿐인 모서리는 서지 않는다.
- 격자 구간(x>0)은 지도 도로 중심선을 따라가고, 왼쪽 타원은 카메라 차선으로 달린다.
- 차(폭 1.14m)가 차로(약 0.33m)보다 넓어 선을 밟는 것은 피할 수 없다. 도로 중앙을 유지하는 것이 목표.
- 남은 과제: 격자 안 주행이 아직 흔들림(도로 중심 이탈 중앙값 약 0.7m), 회전 후 복귀 다듬기.
