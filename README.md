# QR 표식 탐색 자율주행 로봇

2023년 한국항공대학교 자율주행 로봇 경진대회를 위해 만든 ROS 2 프로젝트입니다.
LiDAR로 장애물을 피하면서 주행하고, OAK-D 카메라로 갈색 상자와 QR 번호 1~4를 확인합니다.
QR을 찾은 순간의 로봇 좌표를 저장하며, 네 개를 모두 찾으면 처음 출발한 위치로 돌아가도록 구현했습니다.

대회 당시 작성한 코드는 [`legacy/original_2023.py`](legacy/original_2023.py)에 남겨 두었고,
[`qr_survivor_search/qr_search_node.py`](qr_survivor_search/qr_search_node.py)는 같은 동작을 ROS 2 패키지 형태로 정리한 코드입니다.

## 동작 영상

아래 GIF는 README에서 바로 확인하기 위한 미리보기입니다. 이미지를 누르면 원본 MP4가 열립니다.

### 자율주행 코스

<a href="docs/media/autonomous_course_demo.mp4">
  <img src="docs/media/autonomous_course_preview.gif" alt="자율주행 코스 미리보기" width="850">
</a>

### 카메라 QR 인식

<a href="docs/media/qr_camera_check.mp4">
  <img src="docs/media/qr_camera_preview.gif" alt="카메라 QR 인식 미리보기" width="420">
</a>

## 대회 결과

**2023 한국항공대학교 자율주행 로봇 경진대회 장려상**

<p align="center">
  <img src="docs/media/award.jpg" alt="2023 자율주행 로봇 경진대회 상장" width="650">
</p>

## 프로젝트에서 구현한 내용

- LiDAR 거리값을 이용한 전방 및 좌우 장애물 회피
- 카메라 영상에서 갈색 상자를 검출하고 상자 방향으로 조향
- `pyzbar`를 이용한 QR 번호 1~4 인식
- QR을 확인한 순간의 로봇 위치를 `/qr_point1`~`/qr_point4`로 발행
- 처음 받은 `/pose`를 출발 위치로 저장
- 모든 QR을 찾은 뒤 Nav2 `NavigateToPose`로 출발 위치 복귀
- QR 번호와 진행 상태가 표시된 디버그 영상 발행

## 코드 동작 방식

### 1. 현재 위치와 시작 위치 저장

`_pose_callback()`에서 `/pose`를 계속 받아 현재 위치를 갱신합니다.
노드가 시작된 뒤 처음 들어온 위치는 별도로 저장해 두었다가 마지막 복귀 위치로 사용합니다.

### 2. LiDAR 장애물 회피

`_scan_callback()`에서 최근 LaserScan을 저장하고, `_compute_search_command()`에서 전방·좌측·우측 거리를 확인합니다.
주행 판단 순서는 다음과 같습니다.

1. 전방이 막혀 있으면 정지한 뒤 공간이 더 넓은 쪽으로 회전
2. 전방 왼쪽 또는 오른쪽이 가까우면 속도를 줄이고 반대쪽으로 조향
3. 장애물이 없고 갈색 상자가 보이면 상자 중심을 따라 접근
4. 상자가 보이지 않으면 기본 속도로 직진

장애물 회피를 가장 먼저 판단하도록 해서 카메라가 상자를 보고 있더라도 충돌하지 않게 했습니다.

### 3. 갈색 상자 검출

`_detect_brown_target()`에서 카메라 영상을 HSV로 변환한 뒤 갈색 범위만 마스크로 만듭니다.
가장 큰 윤곽선의 중심이 화면 중심에서 얼마나 벗어났는지 계산하고, 그 오차를 회전 속도에 반영합니다.
상자가 화면에서 크게 보이면 가까이 왔다고 판단하고 전진을 멈춘 뒤 QR이 보이도록 천천히 회전합니다.

### 4. QR 인식과 위치 기록

`_detect_qr_codes()`에서 `pyzbar.decode()`로 QR 내용을 읽습니다.
QR 번호가 `1`, `2`, `3`, `4` 중 하나이고 설정한 프레임 수만큼 연속으로 확인되면 인식을 확정합니다.
같은 번호는 한 번만 저장하며, 인식 당시 로봇 위치를 해당 `/qr_pointN` 토픽으로 발행합니다.

예를 들어 QR 2를 찾으면 다음 토픽으로 위치가 발행됩니다.

```text
/qr_point2
```

### 5. 시작 위치로 복귀

QR 1~4를 모두 찾으면 수동 주행 명령을 멈추고, 저장해 둔 시작 위치를 Nav2 액션 서버로 보냅니다.
복귀 기능이 필요하지 않은 환경에서는 `return_to_start`를 `false`로 바꾸면 됩니다.

## 환경에 따라 수정할 값

주행하면서 바꿀 가능성이 높은 값은 [`config/qr_search.yaml`](config/qr_search.yaml)에 모아 두었습니다.

| 상황 | 수정할 값 | 조정 방법 |
|---|---|---|
| 로봇이 전체적으로 너무 빠름 | `search_linear_speed`, `approach_linear_speed` | 값을 낮춤 |
| 장애물에 너무 가까이 간 뒤 반응함 | `front_stop_distance`, `side_stop_distance` | 값을 높임 |
| 전방 장애물 앞에서 회전이 부족함 | `obstacle_turn_speed` | 값을 높임. 단, `max_angular_speed`보다 커질 수 없음 |
| 벽 옆을 지나갈 때 너무 붙음 | `side_stop_distance`, `side_avoid_turn_speed` | 거리나 회전 속도를 높임 |
| 주행이 좌우로 심하게 흔들림 | `target_steering_gain`, `approach_linear_speed` | 조향 gain과 접근 속도를 낮춤 |
| 갈색 상자를 잘 찾지 못함 | `brown_hsv_lower`, `brown_hsv_upper` | 실제 카메라 영상의 갈색 HSV 범위에 맞춤 |
| 멀리 있는 작은 상자를 무시함 | `minimum_target_area` | 값을 낮춤 |
| 바닥이나 주변 물체를 상자로 잘못 인식함 | `minimum_target_area`, `morphology_kernel_size` | 면적 기준이나 커널 크기를 높임 |
| QR을 지나치면서 인식하지 못함 | `qr_confirmation_frames`, `approach_linear_speed` | 확인 프레임 수 또는 접근 속도를 낮춤 |
| QR을 너무 쉽게 확정함 | `qr_confirmation_frames` | 값을 높임 |
| QR 번호 구성이 달라짐 | `expected_qr_ids` | 사용할 QR 번호 목록으로 변경 |
| 센서 토픽 이름이 다름 | `scan_topic`, `image_topic`, `pose_topic`, `cmd_vel_topic` | 사용하는 로봇의 토픽 이름으로 변경 |
| 시작점 복귀가 실행되지 않음 | `navigate_action_name`, `map_frame`, `pose_topic` | Nav2 액션 이름, 좌표계, 위치 토픽 확인 |
| 디버그 영상을 발행하지 않아도 됨 | `publish_debug_image` | `false`로 변경 |

LiDAR의 장착 방향이나 스캔 각도 기준이 다른 로봇에서는 좌우 판단이 반대로 동작할 수 있습니다.
이 경우에는 `qr_search_node.py`의 `_compute_search_command()`에서 `left`, `right` 구간과 회전 부호를 확인해야 합니다.

## 주요 파일

```text
qr_survivor_search/
├── qr_survivor_search/
│   ├── __init__.py
│   └── qr_search_node.py
├── config/
│   └── qr_search.yaml
├── launch/
│   └── qr_search.launch.py
├── legacy/
│   └── original_2023.py
├── docs/
│   └── media/
├── resource/
│   └── qr_survivor_search
├── package.xml
├── setup.py
├── setup.cfg
├── .gitignore
├── LICENSE
└── README.md
```

- `qr_search_node.py`: 실제 QR 탐색, 장애물 회피, 위치 기록, 복귀 코드
- `qr_search.yaml`: 주행 속도, 장애물 거리, HSV 범위, 토픽 이름 설정
- `qr_search.launch.py`: 메인 노드를 YAML 설정과 함께 실행
- `original_2023.py`: 대회 당시 작성한 원본 코드
- `package.xml`, `setup.py`, `setup.cfg`, `resource/`: ROS 2 Python 패키지를 빌드하고 실행하기 위한 파일
- `.gitignore`: 빌드 결과와 캐시 파일이 GitHub에 올라가지 않도록 제외
- `LICENSE`: 코드 공개 범위를 정한 MIT 라이선스

## 실행 환경

- Ubuntu / ROS 2
- Nav2
- OAK-D 또는 ROS 이미지 토픽을 발행하는 카메라
- 2D LiDAR
- OpenCV, NumPy, `cv_bridge`, `pyzbar`

필요한 패키지 설치:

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

카메라 인식 화면은 다음 명령으로 `rqt_image_view`를 실행한 뒤 `/qr_search/debug_image`를 선택해서 확인할 수 있습니다.

```bash
ros2 run rqt_image_view rqt_image_view
```

QR 위치 메시지 확인 예시:

```bash
ros2 topic echo /qr_point1
```
