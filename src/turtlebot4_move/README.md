# turtlebot4_move

`rc_car_perception`의 YOLO와 depth 계산을 재사용하여 TurtleBot 4가 RC카를
화면 중앙에 두고 일정 거리까지 따라가게 하는 ROS 2 노드입니다.

## 안전 기본값

- 시작 시 `enable_motion=false`이므로 속도 0만 발행합니다.
- 최초 활성화 후에도 `enable_linear_motion=false`라 회전만 허용합니다.
- RC카 또는 LiDAR scan이 오래되면 즉시 정지합니다.
- 영상 촬영 시점과 현재 odometry yaw 차이로 영상 지연을 보정합니다.
- RC카가 크게 치우치면 전진하지 않고 제자리 회전합니다.
- 전방 장애물이 0.45 m 이내이면 전진하지 않습니다.
- RC카와의 목표 거리는 기본 0.80 m입니다.
- 초기 최대 회전 속도는 0.25 rad/s입니다.

기존 `rc_car_perception` 노드를 동시에 실행하지 마세요. 이 노드가 같은
검출 클래스를 직접 재사용하여 YOLO 추론과 주행 제어를 함께 수행합니다.

## 빌드

```bash
cd <rokey_ws>
source /opt/ros/humble/setup.bash
source <turtlebot4_ws>/install/setup.bash
colcon build --symlink-install --packages-select \
  rc_car_perception turtlebot4_move
source install/setup.bash
```

## 실행 및 활성화

먼저 로봇을 도크에서 분리하고 주변을 비운 뒤 실행합니다.

```bash
ros2 launch turtlebot4_move rc_car_follower.launch.py
```

결과 영상을 확인합니다.

```bash
ros2 run rqt_image_view rqt_image_view \
  /robot1/yolo/compare/coordinate_scale/image_raw
```

검출, 거리, LiDAR가 모두 정상인 것을 확인한 다음 회전만 활성화합니다.

```bash
ros2 param set /rc_car_follower enable_motion true
```

RC카가 영상 오른쪽에 있을 때 우회전하고 왼쪽에 있을 때 좌회전하는지
확인합니다. 회전 방향이 올바르고 주변이 비어 있을 때만 전진을 허용합니다.

```bash
ros2 param set /rc_car_follower enable_linear_motion true
```

즉시 정지하려면 다음 명령을 사용합니다.

```bash
ros2 param set /rc_car_follower enable_motion false
```

## Nav2 추종

느리게 움직이는 RC카는 직접 속도 제어 대신 Nav2 목표를 갱신하며 추종할 수
있습니다. Nav2 localization을 먼저 실행하고 기존 `rc_car_follower` 및 별도
YOLO 검출 노드는 종료합니다.

```bash
ros2 launch turtlebot4_map_navigation map_navigation.launch.py
ros2 launch turtlebot4_move rc_car_nav_follower.launch.py
```

기본 영상 입력은 기존 preview RGB와 Wi-Fi Depth 대역폭을 줄이는 16비트
무손실 PNG `compressedDepth`를 사용합니다.

```text
/robot1/oakd/rgb/preview/image_raw
/robot1/oakd/stereo/image_raw/compressedDepth
```

압축 transport가 없는 환경에서는 raw 토픽으로 되돌릴 수 있습니다.

```bash
ros2 launch turtlebot4_move rc_car_nav_follower.launch.py \
  rgb_topic:=/robot1/oakd/rgb/preview/image_raw \
  depth_topic:=/robot1/oakd/stereo/image_raw
```

검출 영상과 TF, Nav2 action server가 정상인지 확인한 뒤 활성화합니다.

```bash
ros2 param set /robot1/rc_car_nav_follower enable_motion true
```

노드는 RC카에서 기본 0.8m 떨어진 목표를 1초 간격으로 갱신합니다. RC카를
1초 동안 찾지 못하면 진행 중인 Nav2 목표를 취소합니다. 이전에 정상 검출된
RC카가 사라진 경우 마지막 화면 방향으로 Nav2 `Spin`을 45도씩 실행합니다.
단, 이동 활성화 후 첫 5초 동안은 카메라와 추론이 안정화되도록 회전하지 않고
정면 검출을 기다립니다. 이 시간은 `initial_search_delay_sec` launch 인자로
바꿀 수 있습니다. 그 이후에는
각 단계마다 0.7초 정지해 영상을 확인합니다. 유효 Depth를 가진 RC카가 연속
3프레임 검출되면 Spin 취소 완료 후 추종을 재개합니다. 최대 8단계 360도
탐색 후에도 찾지 못하면 정지합니다. 시작 후 RC카를 한 번도 검출하지 못한
상태에서는 자동 회전하지 않습니다. 회전 중 Nav2가 전방 충돌을 감지하면
충돌 검사를 무시하지 않고 반대 방향으로 전환해 전체 시야 탐색을 한 번 더
이어갑니다. 반대 방향도 막히면 안전 정지합니다.

검출 영상 출력 QoS는 오래된 영상이 DDS 큐에 쌓이지 않도록 최신 1프레임
best-effort를 사용합니다.

```bash
ros2 param set /robot1/rc_car_nav_follower enable_motion false
```

Nav2 추종 노드와 직접 `/robot1/cmd_vel`을 발행하는 기존 추종 노드를 동시에
실행하지 마세요.

## 고정 웹캠 접근 후 OAK-D 추종 전환

고정 웹캠 호모그래피로 RC카 앞 0.8m 목표를 한 번 전송하고, Nav2가 그 목표에
성공적으로 도착한 뒤 OAK-D Nav2 follower를 자동 활성화할 수 있습니다.
Nav2 localization을 먼저 실행한 다음 통합 launch를 실행합니다.

```bash
ros2 launch turtlebot4_move homography_nav_follow.launch.py
```

통합 launch의 follower는 처음에 비활성 상태입니다. 안정적인 호모그래피 좌표가
검출되면 초기 목표를 한 번만 전송하며, 결과가 `SUCCEEDED`일 때만
`/robot1/rc_car_nav_goal/succeeded`를 통해 follower로 제어권을 넘깁니다.
웹캠 목표가 실패하거나 취소되면 follower는 움직이지 않습니다.
