# turtlebot4_nav2_follower

YOLO bbox 중심, OAK-D depth, CameraInfo를 이용해 RC카를 3차원 점으로
복원하고 TF로 `map` 좌표를 계산합니다. 좌표 검증이 끝난 뒤에는 Nav2의
`NavigateToPose`로 RC카를 따라가며, RC카가 사라지면 주행을 취소하고
`Spin`으로 주변을 나누어 탐색합니다.

이 패키지는 `/robot1/cmd_vel`을 직접 발행하지 않습니다.

## 동작 구조

```text
RGB + depth + CameraInfo
  -> YOLO bbox 중심과 median depth
  -> camera optical 3-D point
  -> TF 변환
  -> /robot1/rc_car/map_point
  -> 0.8 m stand-off goal
  -> /robot1/navigate_to_pose

TARGET_LOST
  -> NavigateToPose 취소 완료
  -> 정지 대기
  -> /robot1/spin 60도
  -> 0.5초 관측
  -> 재검출 또는 다음 60도 탐색
```

## 빌드

```bash
cd /home/rokey/git/a1inteli-jaehyeon
source /opt/ros/humble/setup.bash
source /home/rokey/turtlebot4_ws/install/setup.bash

colcon build --symlink-install --packages-select \
  rc_car_perception turtlebot4_nav2_follower

source /home/rokey/git/a1inteli-jaehyeon/install/setup.bash
```

## 1단계: 좌표 계산 검증

먼저 기존 `turtlebot4_move` follower, teleop, SLAM을 종료합니다. 저장 지도를
이용한 localization을 실행하고 다음 메시지를 기다립니다.

```bash
cd /home/rokey/git/a1inteli-jaehyeon
source /opt/ros/humble/setup.bash
source /home/rokey/turtlebot4_ws/install/setup.bash
source /home/rokey/git/a1inteli-jaehyeon/install/setup.bash

ros2 launch turtlebot4_map_navigation map_navigation.launch.py
```

```text
Localization is ready; starting Nav2 now.
```

새 터미널에서 **움직임이 없는 좌표 검증 노드**를 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/rokey/turtlebot4_ws/install/setup.bash
source /home/rokey/git/a1inteli-jaehyeon/install/setup.bash

ros2 launch turtlebot4_nav2_follower coordinate_check.launch.py
```

계산된 RC카 좌표는 다음 명령으로 확인합니다.

```bash
ros2 topic echo /robot1/rc_car/map_point
```

RViz에서 `Marker` display를 추가하고 토픽을 다음으로 지정하면 빨간 구로
RC카 계산 위치가 표시됩니다.

```text
/robot1/rc_car/target_marker
```

아래 세 가지를 반드시 확인합니다.

1. RC카를 정지시켰을 때 좌표와 Marker가 흔들리지 않는지
2. RC카를 좌우로 옮겼을 때 지도상의 방향이 실제 방향과 맞는지
3. RC카까지의 실제 거리와 지도상 로봇-RC카 거리가 비슷한지

`Waiting for CameraInfo`가 나오면 실제 CameraInfo 토픽을 확인합니다.

```bash
ros2 topic list | grep camera_info
```

preview CameraInfo가 없고 `rgb/camera_info`만 존재한다면 다음처럼 실행합니다.

```bash
ros2 launch turtlebot4_nav2_follower coordinate_check.launch.py \
  camera_info_topic:=oakd/rgb/camera_info
```

## 2단계: Nav2 추종 실행

좌표 검증 노드를 종료한 뒤 실행합니다. `enable_navigation`을 명시해야 실제
이동과 탐색이 시작됩니다.

```bash
source /opt/ros/humble/setup.bash
source /home/rokey/turtlebot4_ws/install/setup.bash
source /home/rokey/git/a1inteli-jaehyeon/install/setup.bash

ros2 launch turtlebot4_nav2_follower rc_car_nav2_follower.launch.py \
  enable_navigation:=true
```

추종 거리를 바꾸려면 다음처럼 실행합니다.

```bash
ros2 launch turtlebot4_nav2_follower rc_car_nav2_follower.launch.py \
  enable_navigation:=true target_distance_m:=1.0
```

실행 중 즉시 Nav2 명령을 비활성화할 수 있습니다.

```bash
ros2 param set /robot1/nav2_follow_manager enable_navigation false
```

상태는 다음 토픽에서 확인합니다.

```bash
ros2 topic echo /robot1/rc_car/follower_state
```

주요 상태는 `TRACKING`, `HOLD_DISTANCE`, `LOST_HOLD`, `SEARCHING`,
`WAITING_FOR_TARGET`입니다.

## 제한 및 안전 사항

- 기존 follower나 teleop처럼 `/robot1/cmd_vel`을 발행하는 노드를 동시에
  실행하지 않습니다.
- 기본 Nav2 최대 전진 속도는 약 `0.26 m/s`이므로 RC카가 계속 이보다
  빠르면 따라잡을 수 없습니다. 탐색은 일시적인 시야 이탈만 완화합니다.
- 기존 RGB-depth 정합은 영상 크기 비율로 좌표를 맞춥니다. 실제 하드웨어에서
  1단계 좌표 검증을 통과하기 전에는 주행을 활성화하지 않습니다.
- 계단, 유리, 낮은 장애물 등 2D LiDAR가 놓치는 환경에서 사용하지 않습니다.
- 첫 주행은 로봇 가까이에서 비상 정지를 준비한 상태로 실시합니다.
