# 센서 융합 과제 — LiDAR + IMU 기울기 보정

수업 과제("NVIDIA Isaac Sim 기반 센서 융합으로 주변 환경 인식하기").
몸이 기울어진 로봇의 2D LiDAR가 바닥을 장애물로 착각하는 문제를 IMU 자세로 보정한다.
Isaac Sim 5.1을 쓰고, ROS 없이 파이썬 스크립트로만 돈다.

**이 폴더는 ROSpider 지식그래프 밖이다.** 문서 검사(`check_graph.py`)에서 제외했다.
진행 기록, 막힌 곳, 실행법을 모두 이 파일 한 곳에 둔다.

| 파일 | 하는 일 | 어디서 |
| --- | --- | --- |
| `fusion.py` | 융합 로직 (numpy만). 직접 돌리면 자체 점검 | 어디서나 |
| `sim.py` | 센서 상자판 장면, 조건 6개 → `data/*.npz`, `data/*.png` | Isaac 컨테이너 |
| `robot_sim.py` | ROSpider 모델판 장면 (판을 기울임), 조건 5개 → `data_robot/` | Isaac 컨테이너, 저장소 USD 필요 |
| `report.py` | 판단 비교 그림 `results*/*.png`, 표 `results*/results.md` | 호스트 |
| `노션노트.md` | 제출용 노션 노트 초안 | — |

## 진행 상황 (2026-10-08)

| 항목 | 상태 |
| --- | --- |
| 센서 상자판 (`sim.py`) | ✅ 완성. 6개 조건, `results/`. LiDAR만 3/6, 융합 5/6 |
| 로봇판 (`robot_sim.py`) | ⚠ **지금은 안 돈다.** 저장소 구조가 바뀐 뒤 고치던 중 (아래 "남은 일") |
| 로봇판 결과 `results_robot/` | 구조 변경 **전** 모델로 낸 결과. LiDAR만 3/5, 융합 4/5 |
| 실시간 센서 패널·스트리밍 | ✅ 동작 (`--stream`). 패널 모양은 노트북 앱에서 아직 직접 확인 못 함 |
| `노션노트.md` | 센서 상자판 기준 초안. 학번·이름·저장소 링크 미입력, 로봇판 미반영 |

### 남은 일 (순서대로)

1. **`robot_sim.py` 스폰 높이.** `world.reset()` 전에 로봇을 `SPAWN_HEIGHT`(0.20 m) 위로 옮긴다.
   지금은 발이 바닥에 박힌 채 시작해 0.2초 만에 튕겨 뒤집힌다.
   `ws/src/rospider_isaac/tools/isaac_bridge.py`의 `SingleXFormPrim(...).set_world_pose(... SPAWN_HEIGHT ...)` 부분을 따른다
2. 새 모델에서 판 기울기(앞 20°, 뒤 −10°)와 팔 접기(`ARM`)를 다시 확인하고, `results_robot/`을 다시 만든다
3. LiDAR가 STL-19P 500빔으로 바뀌었다. 로봇판은 저장소 값을 읽는다. `노션노트.md`의 "LD19 450빔"은 센서 상자판 기준이니, 맞출지 정한다
4. 노션 초안에 로봇판 결과와 실시간 패널 화면(녹화)을 넣는다

## 실행

```bash
cd physical_class
python3 fusion.py                     # 자체 점검 (1초)

# 센서 상자판 (첫 실행 2분쯤)
docker run --rm --gpus all --user root --entrypoint /bin/bash \
  -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -v "$PWD:/pc" \
  rospider-isaac:humble -c "/opt/isaac-venv/bin/python /pc/sim.py; \
  chown -R $(id -u):$(id -g) /pc/data"
python3 report.py                     # → results/

# 로봇판 — 저장소의 ws를 /ws로 붙인다 (로봇 USD·도우미 함수를 읽음)
docker run --rm --gpus all --user root --entrypoint /bin/bash \
  -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -v "$PWD:/pc" -v "$PWD/../ws:/ws" \
  rospider-isaac:humble -c "/opt/isaac-venv/bin/python /pc/robot_sim.py; \
  chown -R $(id -u):$(id -g) /pc/data_robot"
python3 report.py data_robot          # → results_robot/
```

조건은 각 스크립트의 `CONDITIONS`에서, 판단 임계값은 `fusion.py` 맨 위에서 바꾼다.

## 원격으로 보기 (Isaac WebRTC 스트리밍)

조건을 4초씩 돌아가며 계속 보여 준다. `robot_sim.py`는 화면 왼쪽 위에 실시간 패널 "Sensor fusion"을 띄운다.
패널에는 IMU roll·pitch, LiDAR 정면 거리, "LiDAR only"와 "LiDAR + IMU" 판단이 색깔로 0.1초마다 갱신된다.
스트리밍 결과는 `data_gui/`·`data_robot_gui/`에 따로 저장되고, 보고서용 `data*/`는 건드리지 않는다.

```bash
docker run -d --name pc-isaac-stream --gpus all --user root --network host \
  --entrypoint /bin/bash -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \
  -e LIVESTREAM_IP=100.93.33.92 \
  -v "$PWD:/pc" -v "$PWD/../ws:/ws" rospider-isaac:humble -c \
  "/opt/isaac-venv/bin/python /pc/robot_sim.py --stream"   # 또는 sim.py
docker logs -f pc-isaac-stream | grep -E '^(c|r)[0-9]'      # 조건별 판단
docker rm -f pc-isaac-stream                               # 끝낼 때
```

노트북에서 **Isaac Sim WebRTC Streaming Client** 앱으로 서버 주소에 접속한다 (TCP 49100, UDP 47998). 클라이언트는 한 번에 하나만 붙는다.
`LIVESTREAM_IP`는 노트북이 닿는 서버 주소다 (여기선 Tailscale).

## 막힌 곳

| # | 증상 | 원인 | 해결 |
| --- | --- | --- | --- |
| 1 | 센서 상자를 기울여도 IMU가 늘 수평 `(1,0,0,0)` | kinematic 강체는 `set_world_pose`로 자세가 안 바뀐다 | 일반 강체 + 중력 끄기, 놓을 때 속도 0 |
| 2 | 헤드리스 스크린샷이 검은 화면에 LiDAR 광선만 | 장면에 조명이 없다 | DomeLight 추가 |
| 3 | `--gui`로 띄우면 `ERROR_DEVICE_LOST`, 커널 Xid 31 | VNC로 보는 `:0`(tty2)이 뒷면 VT다. 모니터의 활성 화면은 다른 사용자 것(tty3)이었다. NVIDIA는 뒷면 VT에 GPU 출력을 못 한다 | 창 대신 Isaac WebRTC 스트리밍(`--stream`) |
| 4 | 스트리밍 앱이 회색 화면. 서버 로그에 `NVST_CCE_DISCONNECTED` | 신호(TCP)는 붙지만 영상 주소로 Tailscale이 아닌 IP를 알려 줬다 | `publicEndpointAddress`를 `LIVESTREAM_IP`로 고정 |
| 5 | 로봇판: IMU roll·pitch가 뒤바뀜 | 실제 IMU가 몸통에 yaw −90°로 달려 있다 | `fusion.imu_to_lidar(q, 90)`으로 장착 각도 보정 (자체 점검에 포함) |
| 6 | 로봇을 기울이면 뒤집힘 | femur만 굽히면 앞발이 들림 → 뒷다리만 턱에 올리면 발이 모서리에서 미끄러짐 → 팔이 서 있으면 무게중심이 앞발 밖으로 감 | 로봇이 올라선 **판**을 천천히 기울임, 팔은 관절 하나씩 3초에 걸쳐 뒤로 접음, 조건마다 판 위에 다시 올림, 뒤로는 10°만 |
| 7 | 그리퍼가 계속 꿈틀댐 | 5.1 임포터가 mimic 관절을 깨진 채 넣어 손가락에 드라이브가 없다 | mimic을 떼고 `r_joint`의 한계·게인 복사 (`isaac_bridge.py`와 같은 방법) |
| 8 | 저장소 구조 변경 뒤 로봇이 바닥을 뚫고 떨어짐 → 뒤집힘 | 발 충돌이 `end_*`에서 `tibla_*`로 옮겨졌고, 질량 없는 링크가 생겼고, 스폰 높이가 0이다 | 충돌·질량은 고침. **스폰 높이는 남은 일 1** |

## 진행 기록

### 2026-10-08
- 저장소 구조 변경(`rospider_sim/tools` → `rospider_isaac/tools`, 시뮬 URDF 교체)에 맞춰 `robot_sim.py`를 고치기 시작했다
  - import 경로 수정
  - 서 있는 자세(`stance.yaml`)와 LiDAR 사양을 저장소 한 곳에서 읽게 함
  - 발 충돌 `tibla_*`, 질량 없는 링크 처리
  - 스폰 높이에서 멈춤 (막힌 곳 8)
- PC 초기화에 대비해 USB용 전체 백업을 만들었다 (저장소 밖 `~/rospider-backup-20261008/`, 복구 가이드 포함)

### 2026-10-06 ~ 07
- 로봇판 `robot_sim.py`: 로봇이 올라선 판을 앞 20°·뒤 −10°로 기울인다
  - 앞 20°에서 LiDAR만은 0.69 m 바닥을 벽으로 착각해 "감속", 융합은 "안전"
  - 상자 0.6 m는 둘 다 잡고, 거리는 빗변 0.56 m가 수평 0.53 m로 보정됨
  - 뒤 −10°는 빔이 상자 위로 지나가 둘 다 놓침 (융합의 한계 사례)
  - 결과 `results_robot/`
- 실시간 센서 패널, 그리퍼 수정 (막힌 곳 7), Isaac WebRTC 스트리밍 (막힌 곳 3·4)

### 2026-10-06
- 센서 상자판 `sim.py`, 융합 `fusion.py`, 그림·표 `report.py`, 노션 초안
  - 6개 조건 중 LiDAR만 3/6, 융합 5/6
  - 바닥이 보이는 거리는 h / sin θ와 일치 (10°: 0.864 m, 15°: 0.580 m)
