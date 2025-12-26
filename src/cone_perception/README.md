# path_planner_node

# path_planner_node

## 전체 흐름을 아주 쉽게 설명
1. **콘 위치 모으기**  
   - 좌우 카메라/라이다로 얻은 콘 좌표를 `cone_projector_node`가 `base_link` 기준으로 바꿔서 보냅니다.  
   - `cone_odom_transform_node`가 `base_link` 좌표를 TF로 `odom` 프레임으로 변환하면서 색상별로 `/yellow_odom`, `/blue_odom`에 퍼블리시하고 근접 중복을 제거합니다.

2. **중앙선 만들기**  
   - `path_planner_node`는 `odom` 프레임의 노란/파란 콘을 모아 Delaunay 삼각분할로 좌우 콘을 짝지어 중점을 계산합니다.  
   - 좌우가 과도하게 벌어진 경우(`max_pair_longitudinal_gap`, `pair_distance_threshold`)는 버리고, 차량 위치에서 가까운 순서로 경로를 정렬합니다.

3. **경로 스무딩**  
   - 정렬된 중점에 대해 호장 길이 기반 CubicSpline으로 부드럽게 보간하고, 일정 간격(`spline_sample_spacing`)으로 재샘플링합니다.

4. **경로 퍼블리시**  
   - 스무딩한 결과를 `nav_msgs/Path`로 묶어 `odom` 프레임에서 `/global_path`로 퍼블리시합니다.  
   - 옵션에 따라 디버그 마커(`/cone_path_debug`)로 입력 콘, 중점, 최종 경로를 RViz에 함께 표시할 수 있습니다.

## 개요
- `cone_projector_node.py`는 카메라/라이다 좌표를 `base_link`로 변환하고,  
  `cone_odom_transform_node.py`는 이를 다시 `odom` 기준 색상 토픽(`/yellow_odom`, `/blue_odom`)으로 변환해 중복을 정리합니다.
- `cone_perception/path_planner_node.py`는 ACCA 파이프라인과 동일하게 `odom` 프레임 좌표를 받아 중앙선 경로를 만들고 `/global_path`에 `nav_msgs/Path`를 퍼블리시합니다.
- 생성된 경로는 MPC/Stanley 제어기에서 직접 참조합니다.

## 입출력 토픽
- `cone_projector_node` 입력 → 출력  
  - 입력: `/cone_3d_positions_left`, `/cone_3d_positions_right` (카메라/라이다 프레임)  
  - 출력: `/cone_3d_positions_left_bl`, `/cone_3d_positions_right_bl`
- `cone_odom_transform_node` 입력 → 출력  
  - 입력: `/cone_3d_positions_left_bl`, `/cone_3d_positions_right_bl`  
  - 출력: `/yellow_odom`, `/blue_odom`
- `path_planner_node` 입력 → 출력  
  - 입력: `/yellow_odom`, `/blue_odom`, `/odometry/filtered`(기본)  
  - 출력: `/global_path` (`frame_id = odom`), 디버그 마커 `/cone_path_debug` (선택)

## 주요 파라미터 (일부 발췌)
- `cone_odom_transform_node`  
  - `left_input_topic`, `right_input_topic`: 입력 좌/우 콘 토픽. 기본 `/cone_3d_positions_left_bl`, `/cone_3d_positions_right_bl`.  
  - `target_frame`: 변환 대상 프레임. 기본 `odom`.  
  - `duplicate_distance`: 동일 색상 콘으로 취급할 최대 거리. 기본 0.45 m.  
  - `max_points`: 색상별로 보관할 최대 포인트 개수.
- `path_planner_node`  
  - `yellow_topic`, `blue_topic`: 색상별 입력 토픽. 기본 `/yellow_odom`, `/blue_odom`.  
  - `odometry_topic`: 차량 위치를 가져올 오돔 토픽. 기본 `/odometry/filtered`.  
  - `pair_distance_threshold`, `edge_length_threshold`, `max_pair_longitudinal_gap`, `max_center_offset`: 좌·우 콘을 짝지을 때 허용 범위.  
  - `waypoint_distance_threshold`, `min_waypoints`: 중앙선 정렬 과정에서 허용 거리와 최소 웨이포인트 수.  
  - `spline_sample_spacing`, `spline_smoothing`: CubicSpline 재샘플링 간격과 평활 정도.  
  - `publish_markers`, `marker_topic`: 디버그 마커 발행 여부와 토픽 이름.

## 알고리즘 흐름
1. 좌/우 콘을 `cone_odom_transform_node`가 `odom` 프레임으로 변환하고 가까운 포인트는 중복 제거합니다.
2. `path_planner_node`는 색상별 리스트를 바탕으로 **Delaunay 삼각분할**을 수행하여 좌·우 콘 쌍의 중점을 추출합니다(거리·간격 조건을 만족하는 경우만 채택).
3. 차량 현재 위치에서 가까운 중점부터 순차적으로 탐색해 경로를 구성하고, 간격이 `waypoint_distance_threshold`를 벗어나면 중단합니다.
4. CubicSpline을 이용해 경로를 부드럽게 보간하고, 일정 간격으로 재샘플링된 포인트를 `Path` 메시지로 퍼블리시합니다.


## 아주 쉬운 요약
- **콘 모으기:** 좌우 콘 위치를 받아서 차 기준 좌표로 바꿉니다. 뒤에 있는 콘이나 너무 먼 콘은 자동으로 버립니다.
- **중심선 찾기:** 서로 다른 색 콘을 연결해 중점을 찍고, 차에서 가까운 순서대로 길을 만듭니다.
- **길 다듬기:** 스플라인으로 부드럽게 만들고 일정 간격으로 다시 샘플링한 뒤 `/global_path`에 퍼블리시합니다.
- **한 바퀴 체크:** 오돔 위치가 다시 출발점 근처로 오면 “한 바퀴 완료”로 보고, 오래된 콘을 정리한 뒤 다음 랩을 위한 깨끗한 데이터를 유지합니다.

## 안정적 경로 생성을 위한 체크리스트
- **센터라인 입력 품질**: `cone_projector_node`가 양쪽 콘을 꾸준히 퍼블리시해야 하며, TF (`lidar_link` → `base_link`)가 최신이어야 합니다.
- **간격 파라미터 조정**: 트랙 폭이 넓거나 콘이 거칠게 검출될 경우 `max_edge_length`를 늘리고, 노이즈가 많으면 줄여 중심선 노이즈를 억제합니다.
- **정렬 거리**: `waypoint_order_dist`는 콘 간격보다 약간 크게 설정하면 경로가 끊어지지 않습니다. 너무 작으면 경로 길이가 짧아질 수 있습니다.
- **샘플 수/평활화**: `path_points`와 `spline_smooth` 값으로 MPC의 horizon과 샘플 간격을 맞춰 줍니다. 너무 큰 smoothing은 커브 apex를 무디게 할 수 있습니다.
- **주행 빈도**: `planner_frequency`는 제어기 갱신 속도와 유사하거나 조금 높게 설정합니다. DDS 지연이 있으면 10 Hz 이하로 낮춰 패킷 충돌을 줄입니다.
- **빈 경로 처리**: 빈 경로가 잦으면 입력 토픽 드롭 여부와 TF 에러 로그(`TF ... fail`)를 점검합니다.


## 알려진 제한 및 향후 개선
- 현 구현은 좌/우 콘이 모두 존재해야 경로를 생성합니다. 싱글 콘 라인(예: 진입/출구) 대응은 추가 로직이 필요합니다.
- Delaunay 분할은 outlier에 민감합니다. 추후 RANSAC 기반 차선 추정이나 칼만 필터를 도입하면 안정성을 높일 수 있습니다.
- 빈 경로 퍼블리시는 제어기의 안전 정지를 유도하지만, 필요 시 마지막 정상 경로를 일정 시간 유지하도록 수정할 수 있습니다.
