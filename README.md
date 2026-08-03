# a1inteli

ROS 2 Humble 기반 TurtleBot 4 프로젝트입니다. OAK-D 영상에서 RC카를 검출하고
따라가는 기능, LiDAR SLAM 지도 생성·저장, 저장한 지도를 이용한 Nav2 주행을
포함합니다.

## 주요 패키지

- `rc_car_perception`: YOLO11 RC카 검출, depth 정렬 및 거리 측정
- `turtlebot4_move`: 영상 중앙 정렬, 지연 보정, LiDAR 안전 정지를 포함한 RC카 추종
- `turtlebot4_mapping`: SLAM Toolbox 지도 생성, PNG/YAML 및 초기 위치 저장
- `turtlebot4_map_navigation`: 저장된 지도와 초기 위치를 불러와 Nav2 주행
- `turtlebot4_nav2_follower`: YOLO/depth 좌표를 이용한 Nav2 RC카 추종·재탐색
- `turtlebot4_beep`, `turtlebot4_pubsub`, `day3`: ROS 2 실습 코드

## 준비

- Ubuntu 및 ROS 2 Humble
- 별도로 설치된 TurtleBot 4 ROS 2 워크스페이스
- Python 의존성: `pip install -r requirements.txt`

## 빌드

```bash
source /opt/ros/humble/setup.bash
source /home/rokey/turtlebot4_ws/install/setup.bash

colcon build --symlink-install --packages-select \
  rc_car_perception turtlebot4_move \
  turtlebot4_mapping turtlebot4_map_navigation \
  turtlebot4_nav2_follower

source install/setup.bash
```

각 기능의 실행 방법과 주의사항은 다음 문서를 참고하세요.

- [RC카 검출](src/rc_car_perception/README.md)
- [RC카 추종](src/turtlebot4_move/README.md)
- [지도 생성과 저장](src/turtlebot4_mapping/README.md)
- [Nav2 지도 주행](src/turtlebot4_map_navigation/README.md)
- [Nav2 RC카 추종](src/turtlebot4_nav2_follower/README.md)
