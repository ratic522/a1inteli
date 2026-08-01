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
