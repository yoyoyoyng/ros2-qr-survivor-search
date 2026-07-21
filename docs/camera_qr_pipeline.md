# 카메라 기반 QR 확인 파이프라인

## 목적

이 프로젝트에서 카메라는 상자에 부착된 숫자 QR을 확인하는 센서입니다.
카메라가 QR ID를 확인하면 그 순간 localization이 제공한 **로봇의 현재
pose**를 기록합니다. QR 표식의 실제 3차원 위치를 카메라로 계산하는
구조는 아닙니다.

## ROS 2 노드 처리 순서

```mermaid
sequenceDiagram
    participant Camera as OAK-D camera
    participant Node as qr_search_node
    participant Decoder as pyzbar
    participant Pose as localization
    participant Debug as debug image
    participant Point as qr_pointN

    Camera->>Node: sensor_msgs/Image
    Node->>Decoder: BGR frame
    Decoder-->>Node: QR payload and polygon
    Node->>Node: validate ID 1-4
    Node->>Node: confirm across consecutive frames
    Node->>Debug: polygon, ID, progress overlay
    Pose-->>Node: current robot pose
    Node->>Point: PointStamped at detection pose
```

기본값은 `qr_confirmation_frames: 2`입니다. 같은 숫자 QR이 연속 두
프레임에서 보일 때 확정하며, 화면에서 사라지면 해당 후보 카운트는 다시
0으로 돌아갑니다. 이미 확정한 ID는 다시 발행하지 않습니다.

## 디버그 영상에 표시되는 정보

`/qr_search/debug_image`에는 다음 정보가 표시됩니다.

- QR 경계 다각형
- `QR 2 CAMERA CHECK 1/2`와 같은 후보 확인 상태
- `QR 2 CONFIRMED`와 같은 확정 상태
- 전체 진행률과 확정된 ID 목록
- `SEARCHING`, `RETURNING`, `DONE` 임무 상태
- 갈색 상자 검출 중심, 중심 오차, 화면 면적 비율

확인 명령은 다음과 같습니다.

```bash
ros2 run rqt_image_view rqt_image_view /qr_search/debug_image
```

화면이 연결된 개발 PC에서는 `show_debug_window`를 켜도 됩니다.

```bash
ros2 run qr_survivor_search qr_search_node --ros-args \
  -p show_debug_window:=true
```

로봇이 headless 환경이면 OpenCV 창을 켜지 말고 디버그 영상 토픽만
사용하는 편이 안전합니다.

## ROS 없이 카메라만 확인하기

`tools/qr_camera_check.py`는 주행과 ROS 통신을 제외하고 QR 카메라 인식만
시험하는 독립 도구입니다. 웹캠 인덱스는 보통 `0`입니다.

```bash
python3 tools/qr_camera_check.py --source 0
```

OAK-D 또는 다른 카메라가 동영상 파일을 만든 경우 파일 경로도 사용할 수
있습니다.

```bash
python3 tools/qr_camera_check.py \
  --source camera_capture.mp4 \
  --expected 1 2 3 4 \
  --confirm-frames 2 \
  --output annotated_qr_check.mp4
```

이 도구의 출력은 `Camera QR component demo`로 사용할 수 있습니다. 전체
자율주행, 장애물 회피, 위치 발행, 시작점 복귀까지 실행했다는 증거는
아닙니다.

## 새 데모를 정직하게 촬영하는 방법

원래 대회 영상이 없을 때는 다음 구성이 가장 명확합니다.

1. 카메라 또는 로봇이 QR 1~4를 순서대로 바라보는 장면을 촬영합니다.
2. 같은 화면에 `/qr_search/debug_image`를 함께 녹화합니다.
3. 터미널에서 `/qr_point1`~`/qr_point4` 메시지가 한 번씩 발행되는 모습을
   보여 줍니다.
4. 전체 주행을 재현하지 못했다면 영상 제목에 `Component demo`를 넣습니다.
5. Gazebo나 RViz를 사용한 경우 시작 화면과 설명에 `Simulation`을 넣습니다.

다른 팀의 주행 영상은 이 과정의 대체물이 아닙니다. 허가를 받은 경우에도
`Course reference footage`로만 분리해야 합니다.

## 튜닝 포인트

- QR이 흔들리며 끊겨 보이면 `qr_confirmation_frames`를 1로 낮추기보다
  조명, 초점, 해상도, 카메라 거리를 먼저 조정합니다.
- 오인식이 반복되면 값을 3~5로 높일 수 있지만 빠르게 지나가는 QR을 놓칠
  수 있습니다.
- 작은 QR이 읽히지 않으면 카메라 해상도, 렌즈 초점, QR 인쇄 크기를 먼저
  확인합니다.
- 역광과 반사는 `pyzbar` 판독률을 크게 낮출 수 있습니다.
- 디버그 영상 발행이 네트워크에 부담되면 `publish_debug_image: false`로
  끌 수 있습니다.
