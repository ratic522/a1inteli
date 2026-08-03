# rc_car_perception

TurtleBot 4 OAK-D의 320×320 preview RGB에서 YOLO11로 `RCcar`와 `dummy`를
검출합니다. 704×704 원본 depth는 리사이즈하지 않고 검출 ROI 좌표만
`704/320` 비율로 변환하여 거리 중앙값을 계산합니다.

## 토픽

- RGB 입력: `/robot1/oakd/rgb/preview/image_raw`
- Depth 입력: `/robot1/oakd/stereo/image_raw`
- 결과 영상: `/robot1/yolo/compare/coordinate_scale/image_raw`
- 가장 가까운 객체 거리: `/robot1/yolo/compare/coordinate_scale/distance_m`

## 빌드

```bash
cd <rokey_ws>
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rc_car_perception
source install/setup.bash
```

`ultralytics`가 없다면 별도로 설치해야 합니다.

## 실행

```bash
ros2 run rc_car_perception coordinate_scale_detector
```

또는:

```bash
ros2 launch rc_car_perception coordinate_scale.launch.py
```

기본 confidence는 두 클래스 모두 `0.70`입니다. 변경 예:

```bash
ros2 run rc_car_perception coordinate_scale_detector --ros-args \
  -p confidence:=0.75 \
  -p 'device:="0"'
```

결과 영상:

```bash
ros2 run rqt_image_view rqt_image_view \
  /robot1/yolo/compare/coordinate_scale/image_raw
```

거리값:

```bash
ros2 topic echo /robot1/yolo/compare/coordinate_scale/distance_m
```

## 고정 천장 웹캠 호모그래피

고정 웹캠 픽셀을 Nav2의 `map` 좌표로 바꾸는 기능은 기존 OAK-D depth 노드와
별도의 노드로 구성되어 있습니다. 보정에 사용하는 점은 모두 같은 바닥 평면의
점이어야 합니다. 벽 모서리를 쓸 때는 벽 위가 아니라 **벽과 바닥이 맞닿는 점**을
선택합니다.

### 1. 기준점 준비

`config/map_points.example.csv`를 복사하고 RViz에서 확인한 실제 좌표로
수정합니다. 최소 4점, 권장 8~12점을 화면 전체에 넓게 분산합니다.

```csv
label,map_x,map_y
upper_left_floor_corner,-1.20,2.35
upper_right_floor_corner,3.10,2.40
lower_right_floor_corner,3.05,-1.15
lower_left_floor_corner,-1.18,-1.10
```

RViz 좌표는 `Publish Point` 도구로 `/clicked_point`를 확인할 수 있습니다.

```bash
ros2 topic echo /clicked_point
```

### 2. 보정용 정지 영상 저장

실제 검출에 사용할 웹캠과 **동일한 해상도·crop·왜곡 보정 상태**의 한 프레임을
PNG로 준비합니다. `image_view`를 사용할 경우 예시는 다음과 같습니다.

```bash
ros2 run image_view image_saver --ros-args \
  -r image:=/external_camera/image_raw
```

렌즈 왜곡 보정을 사용할 예정이면 원본이 아닌 undistort된 토픽에서 저장하고,
검출 노드에도 반드시 같은 토픽을 넣습니다.

### 3. 영상 기준점 클릭 및 행렬 생성

CSV에 적은 순서와 정확히 같은 순서로 영상의 점을 클릭합니다. `u`는 마지막 점
취소, `s` 또는 Enter는 저장, `q`는 종료입니다.

```bash
ros2 run rc_car_perception homography_calibrator -- \
  --image frame0000.png \
  --map-points src/rc_car_perception/config/map_points.csv \
  --output src/rc_car_perception/config/homography.yaml
```

도구는 RANSAC inlier 수와 각 점의 재투영 오차를 출력합니다. 중앙은 약 5 cm,
가장자리는 약 10 cm 이내를 목표로 하고, 15~20 cm 이상이면 잘못 대응한 점을
수정하거나 외곽 기준점을 추가합니다. 출력 YAML에는 행렬뿐 아니라 기준점,
inlier, 오차 및 보정 해상도도 함께 기록됩니다.

### 4. 검출 좌표를 RViz에서 검증

```bash
ros2 launch rc_car_perception fixed_camera_homography.launch.py \
  homography_path:=$PWD/src/rc_car_perception/config/homography.yaml \
  image_topic:=/external_camera/image_raw
```

압축 영상이면 토픽과 옵션을 함께 변경합니다.

```bash
ros2 launch rc_car_perception fixed_camera_homography.launch.py \
  homography_path:=$PWD/src/rc_car_perception/config/homography.yaml \
  image_topic:=/external_camera/image_raw/compressed \
  compressed_input:=true
```

발행 토픽:

- `/external_camera/rc_car_map_point` (`geometry_msgs/PointStamped`, `frame_id=map`)
- `/external_camera/detection_markers` (`visualization_msgs/MarkerArray`)
- `/external_camera/homography/image_raw` (박스 하단점과 map 좌표 표시 영상)

RViz에서 MarkerArray display를 추가해 `/external_camera/detection_markers`를
선택합니다. 바닥에 실제 좌표를 아는 검증점 5개 이상을 별도로 두고 RC카를
올려놓아 오차를 확인한 뒤에만 Nav2 목표 생성에 연결합니다. 현재 노드는 안전을
위해 RC카 좌표를 Nav2 goal로 직접 전송하지 않습니다.

카메라 위치, 각도, 초점, 해상도, crop 중 하나라도 바뀌면 다시 보정해야 합니다.
