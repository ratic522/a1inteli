# turtlebot4_mapping

TurtleBot 4의 기존 `turtlebot4_navigation/slam.launch.py`를 재사용하여
SLAM Toolbox와 RViz를 실행하고, 완성된 지도를 패키지의 `maps` 폴더에
저장하기 위한 패키지입니다.

## 1. 빌드

```bash
cd <rokey_ws>
source /opt/ros/humble/setup.bash
source <turtlebot4_ws>/install/setup.bash
colcon build --symlink-install --packages-select turtlebot4_mapping
source install/setup.bash
```

## 2. SLAM과 RViz 실행

RC카 추종 노드와 Nav2 주행 노드는 종료한 뒤 실행합니다.
도킹 해제 후 로봇 정면을 긴 벽 또는 통로와 평행하게 맞추고 완전히
정지시킨 다음 실행합니다.

```bash
ros2 launch turtlebot4_mapping mapping.launch.py
```

기본적으로 다음 순서가 자동 실행됩니다.

1. `/robot1/odom`을 수신하고 로봇이 1초 이상 정지했는지 확인
2. `/robot1/reset_pose`를 호출하여 현재 위치와 방향을 `(0, 0, 0°)`으로 설정
3. odom이 실제로 0으로 변경됐는지 확인
4. SLAM Toolbox와 RViz 실행

다음 로그가 나온 후부터 로봇을 움직입니다.

```text
Odometry reset verified: x=0, y=0, yaw=0 deg.
Odometry is ready; starting SLAM and RViz.
```

초기화를 사용하지 않을 때만 다음처럼 실행합니다.

```bash
ros2 launch turtlebot4_mapping mapping.launch.py reset_odom:=false
```

odom 초기화는 현재 로봇 정면을 0도로 정할 뿐 벽 방향을 자동으로 찾지는
않습니다. 반듯한 지도를 원하면 실행 전에 로봇을 벽과 평행하게 맞춰야
합니다.

기본 네임스페이스는 `robot1`입니다. 네임스페이스가 없다면 다음처럼
실행합니다.

```bash
ros2 launch turtlebot4_mapping mapping.launch.py namespace:=
```

## 3. 키보드로 지도 작성

새 터미널에서 다음을 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source <turtlebot4_ws>/install/setup.bash
source <rokey_ws>/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/robot1/cmd_vel
```

천천히 이동하면서 모든 벽과 통로를 스캔합니다. 같은 장소로 돌아와
RViz에서 loop closure가 반영된 것을 확인합니다.

저장 직전에는 다음 Nav2 실행 때 로봇을 놓을 **반복 가능한 시작 자세**로
이동한 뒤 완전히 정지합니다. 예를 들어 항상 도킹 해제 직후 Nav2를
실행한다면 `dock -> undock -> 정지` 상태에서 저장합니다.

## 4. 지도 저장

새 터미널에서 지도 이름을 정하여 저장합니다. 패키지 기본 이미지 형식은
PNG이며, 아래 예시는 `my_map`입니다.

```bash
source /opt/ros/humble/setup.bash
source <turtlebot4_ws>/install/setup.bash
source <rokey_ws>/install/setup.bash
ros2 launch turtlebot4_mapping save_map.launch.py map_name:=my_map
```

성공하면 다음 파일이 생성됩니다.

```text
maps/my_map.yaml
maps/my_map.png
maps/my_map.pose.yaml
```

`my_map.pose.yaml`에는 저장 순간의 `map -> base_link` 위치와 방향이
기록됩니다. 터미널에 다음 형식의 메시지가 나타나야 정상입니다.

```text
Saved navigation start pose: x=..., y=..., yaw=... deg
```

지도와 자세가 모두 저장된 것을 확인한 뒤 SLAM과 teleop을 종료합니다.
다른 형식이 필요한 경우에만 `image_format:=pgm`처럼 지정합니다. 저장 후
패키지를 다시 빌드하면 설치 공간에도 세 파일이 포함됩니다.

중요: SLAM을 시작한 순간의 자세가 항상 `(0, 0, 0)`이며, 지도 저장 순간의
자세는 보통 `(0, 0, 0)`이 아닙니다. 이 패키지는 고정된 0도 대신 저장된
자세를 다음 AMCL 초기 위치로 사용합니다.
