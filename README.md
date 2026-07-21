# ROS 2 QR Survivor Search Robot

> **OAK-D 카메라 QR 인식 · LiDAR 장애물 회피 · 탐지 위치 기록 · Nav2 시작점 복귀**

2023년 한국항공대학교 자율주행 로봇 경진대회를 위해 구현한 ROS 2 프로젝트입니다. 로봇은 QR 표식이 부착된 상자를 탐색하고, 카메라로 숫자 QR 1~4를 확인한 순간의 로봇 위치를 기록합니다. 모든 QR을 찾으면 저장해 둔 시작 위치로 복귀합니다.

## Demo

### 자율주행 코스

[![자율주행 코스 영상](docs/media/autonomous_course_demo.jpg)](docs/media/autonomous_course_demo.mp4)

**[▶ 자율주행 코스 영상 보기](docs/media/autonomous_course_demo.mp4)**

### 카메라 QR 인식 확인

[![카메라 QR 인식 영상](docs/media/qr_camera_check.jpg)](docs/media/qr_camera_check.mp4)

**[▶ 카메라 QR 인식 영상 보기](docs/media/qr_camera_check.mp4)**

영상 자료는 저장소와 포트폴리오 게시에 대한 사용 허가를 받아 수록했습니다. 공개용 코드는 대회 당시 로직을 기반으로 구조와 파라미터를 정리한 버전입니다.

## 프로젝트 결과

- **2023 한국항공대학교 자율주행 로봇 경진대회 장려상**
- QR 탐색, 장애물 회피, 위치 기록, 시작점 복귀를 하나의 ROS 2 노드에 통합

## 핵심 기능

- OAK-D RGB 영상과 `pyzbar`를 이용한 숫자 QR 1~4 인식
- 연속 프레임 확인과 중복 등록 방지
- QR 경계, ID, 진행률이 표시된 디버그 영상 발행
- QR 탐지 시점의 로봇 위치를 `/qr_point1`~`/qr_point4`로 발행
- LiDAR 기반 전방·측면 장애물 회피
- 갈색 상자를 HSV로 검출해 목표 방향으로 조향
- 모든 QR 탐지 후 Nav2 `NavigateToPose`로 시작점 복귀

## 시스템 흐름

```mermaid
flowchart LR
    CAM[OAK-D RGB] --> QR[QR decode]
    CAM --> BOX[Brown box detection]
    SCAN[LaserScan] --> AVOID[Obstacle avoidance]
    POSE[Localization pose] --> RECORD[Detection pose record]
    QR --> RECORD
    QR --> DONE{QR 1-4 complete?}
    AVOID --> CTRL[Velocity controller]
    BOX --> CTRL
    CTRL --> CMD[/cmd_vel]
    DONE -- No --> CTRL
    DONE -- Yes --> NAV[Nav2 return to start]
```

## 카메라 QR 인식

카메라 콜백에서는 다음 순서로 QR을 확인합니다.

1. ROS `Image`를 `CvBridge`로 OpenCV BGR 이미지로 변환
2. `pyzbar.decode()`로 QR payload 판독
3. 숫자 1~4인지 확인하고 연속 프레임 조건을 만족하면 확정
4. QR 테두리와 번호를 디버그 영상에 표시
5. 현재 localization pose를 해당 `/qr_pointN` 토픽으로 발행

디버그 영상 확인:

```bash
ros2 run rqt_image_view rqt_image_view /qr_search/debug_image
```

ROS 없이 QR 인식만 확인:

```bash
python3 tools/qr_camera_check.py --source 0
```

## ROS 인터페이스

| 구분 | 기본 이름 | 메시지/액션 | 역할 |
|---|---|---|---|
| 구독 | `/scan` | `sensor_msgs/LaserScan` | 장애물 거리 |
| 구독 | `/oakd/rgb/preview/image_raw` | `sensor_msgs/Image` | QR 및 갈색 상자 검출 |
| 구독 | `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | 현재 위치와 초기 위치 |
| 발행 | `/cmd_vel` | `geometry_msgs/Twist` | 주행 속도 명령 |
| 발행 | `/qr_point1`~`/qr_point4` | `geometry_msgs/PointStamped` | QR 탐지 시점 로봇 위치 |
| 발행 | `/qr_search/debug_image` | `sensor_msgs/Image` | 인식 결과 영상 |
| 액션 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | 시작점 복귀 |

> `/qr_pointN`은 QR 표식의 절대 좌표가 아니라 **QR을 확인한 순간의 로봇 위치**입니다.

## 저장소 구조

```text
ros2-qr-survivor-search/
├── qr_survivor_search/
│   └── qr_search_node.py
├── config/
│   └── qr_search.yaml
├── launch/
│   └── qr_search.launch.py
├── tools/
│   └── qr_camera_check.py
├── legacy/
│   └── original_2023.py
├── docs/
│   ├── implementation_notes.md
│   └── media/
├── package.xml
├── setup.py
└── README.md
```

## 필요 환경

- Ubuntu + ROS 2
- Nav2
- OAK-D 또는 ROS 이미지 토픽을 제공하는 카메라
- 2D LiDAR
- `cv_bridge`, OpenCV, NumPy, `pyzbar`, `libzbar0`

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy python3-pyzbar libzbar0
```

## 빌드 및 실행

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/yoyoyoyng/ros2-qr-survivor-search.git

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch qr_survivor_search qr_search.launch.py
```

환경에 따라 `config/qr_search.yaml`에서 토픽 이름, 속도, 장애물 거리, HSV 범위를 조정합니다.

## 공개용 코드 정리

대회 당시의 핵심 동작은 유지하면서 GitHub 공개용으로 다음 구조를 개선했습니다.

- `/cmd_vel` 발행을 단일 제어 루프로 통합
- LaserScan 고정 인덱스를 각도 기반 sector 계산으로 변경
- 속도와 거리 기준을 YAML 파라미터로 분리
- QR 연속 프레임 확인 및 디버그 영상 추가
- Nav2 비동기 목표 전송과 결과 처리

세부 내용은 [`docs/implementation_notes.md`](docs/implementation_notes.md)에 정리했습니다.

## License

MIT License. `package.xml`, `setup.py`, `LICENSE`의 이름과 이메일은 공개 전 최종 확인하세요.
