---
id: index-onboarding
title: 팀원 온보딩
type: guide
status: active
updated: 2026-10-13
tags: [onboarding, ros, docker]
related: [index-root, guide-setup-ko, doc-contributing]
---

# 팀원 온보딩

ROS가 처음이어도, 도커가 처음이어도 괜찮습니다. 이 문서만 따라 하면
로봇을 화면에 띄우는 데까지 갑니다. 30분에서 1시간 정도 걸립니다.

---

## 1. 우리가 뭘 만드나

여섯 다리로 걸어다니는 로봇에 팔이 하나 달려 있습니다.
**이 로봇이 스스로 걸어가서, 바닥에 흩어진 젠가 블록을 집어, 3개씩 3층으로 쌓습니다.**

로봇은 10월 2주차에 옵니다. 그때까지는 **컴퓨터 안의 가상 로봇**으로 개발합니다.
게임처럼 물리 엔진 위에 로봇 모델을 띄워놓고, 실제 로봇에 보낼 명령을
똑같이 보내보는 겁니다. 이걸 시뮬레이션이라고 합니다.

이렇게 하는 이유는 세 가지입니다.

- 로봇이 아직 없음
- 실물은 떨어뜨리면 부서지고 배터리도 60분밖에 안 감
- 시뮬에서 짠 코드가 실물에서 거의 그대로 돌아감

---

## 2. 용어 최소한만

### ROS 2

로봇용 소프트웨어를 만들 때 쓰는 **공통 규격**입니다. 프로그램 하나가
다 하는 게 아니라, 작은 프로그램 여러 개가 서로 메시지를 주고받는 구조입니다.

- **노드(node)** — 작은 프로그램 하나. "카메라 읽는 놈", "팔 움직이는 놈" 같은 것
- **토픽(topic)** — 노드끼리 메시지를 주고받는 통로. 라디오 주파수라고 생각하면 됩니다.
  카메라 노드가 `/camera/image` 라는 주파수로 방송하면, 듣고 싶은 노드가 알아서 구독합니다
- **패키지(package)** — 관련된 노드와 설정 파일을 묶은 폴더 하나
- **워크스페이스(workspace)** — 패키지들을 모아둔 작업 폴더. 우리는 `ws/`

우리가 쓰는 버전은 **ROS 2 Humble**입니다. Ubuntu 22.04에서 돕니다.

### 도커

**"프로그램이 돌아가는 환경을 통째로 담아 놓은 상자"**입니다.

로봇 소프트웨어는 필요한 프로그램이 수십 개고 버전이 조금만 달라도 안 돕니다.
각자 노트북에 직접 깔면 누구는 되고 누구는 안 되는 지옥이 열립니다.
그래서 **똑같은 상자를 다 같이 쓰는 겁니다.**

- **이미지(image)** — 상자의 설계도. 한 번 만들어두면 누구나 똑같이 만들 수 있음
- **컨테이너(container)** — 설계도로 실제로 만든 상자. 여기 안에서 작업합니다
- **마운트(mount)** — 상자 안팎을 잇는 통로. 우리 코드 폴더는 상자 밖(내 컴퓨터)에 두고
  상자 안에서 열어 씁니다

중요한 점 하나. **컨테이너를 지워도 코드는 안 없어집니다.** 코드는 내 컴퓨터의
`ws/` 폴더에 있고, 컨테이너는 그걸 들여다보는 것뿐입니다. 뭔가 꼬이면
컨테이너를 지우고 다시 만들면 됩니다. 겁내지 마세요.

### 시뮬레이터

| 이름 | 뭐하는 건가 | 우리 쓰임 |
| --- | --- | --- |
| **RViz** | 로봇 상태를 그림으로 보여주는 도구. 물리 없음 | 모델이 제대로 생겼나 확인 |
| **Gazebo** | 중력, 충돌이 있는 가상 세계 | 메인 |
| **MuJoCo** | 물리 계산이 정밀한 시뮬레이터 | 나중에 필요하면 |
| **Isaac Sim** | NVIDIA제, 무겁지만 화려함 | 안 써도 됨 |

RViz와 Gazebo는 헷갈리기 쉬운데, **RViz는 "보여주는" 도구고 Gazebo는 "시뮬레이션하는"
도구**입니다. RViz에서는 로봇이 안 넘어집니다. 그림이니까요.

---

## 3. 준비물

Ubuntu 22.04가 깔린 노트북이면 됩니다. GPU는 없어도 됩니다.

| | 최소 | 편함 |
| --- | --- | --- |
| RAM | 8GB | 16GB |
| 디스크 여유 | 30GB | 50GB |

**윈도우만 있는 경우**: WSL2를 깔면 됩니다. 화면이 좀 느립니다.
**맥만 있는 경우**: Gazebo 화면이 제대로 안 뜹니다. 학교 실습실 PC를 쓰거나
우분투를 따로 설치하는 게 낫습니다.

막히면 혼자 두 시간 붙잡지 말고 바로 물어보세요.

---

## 4. 설치 (한 번만)

터미널을 열고 순서대로 붙여넣습니다.

### 4-1. 도커 설치

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-plugin git
sudo usermod -aG docker $USER
```

**여기서 로그아웃했다가 다시 로그인하세요.** 안 하면 다음 단계에서 권한 오류가 납니다.

확인:

```bash
docker run hello-world
```

`Hello from Docker!` 가 나오면 성공입니다.

### 4-2. 저장소 받기

```bash
git clone https://github.com/rospider/rospider.git ~/rospider   # 팀 저장소 (비공개, 조직 rospider)
cd ~/rospider
```

### 4-3. 상자 만들기

```bash
cd ~/rospider/docker
chmod +x run.sh
./run.sh build
```

**10분에서 20분 걸립니다.** 커피 마시고 오세요. 인터넷에서 수 GB를 받습니다.
중간에 빨간 글씨가 지나가도 마지막에 멈추지 않았으면 대개 괜찮습니다.

---

## 5. 첫 실행

```bash
cd ~/rospider/docker
./run.sh shell
```

프롬프트가 `dev@...:~/ws$` 로 바뀌면 **상자 안에 들어온 겁니다.**
여기서부터는 상자 안에서 치는 명령입니다.

```bash
ros2 --help
```

도움말이 나오면 ROS가 살아 있는 겁니다.

### 화면이 뜨는지 확인

```bash
rviz2
```

창이 하나 뜨면 성공입니다. **안 뜨면** 상자에서 나가지 말고 새 터미널을 열어
내 컴퓨터에서 이걸 치세요.

```bash
xhost +local:docker
```

그리고 다시 `rviz2`.

### 나가기

```bash
exit
```

상자는 계속 돌고 있습니다. 완전히 끄려면 `./run.sh down`.

---

## 6. 코드 빌드

ROS는 소스를 고치면 **빌드**를 해야 반영됩니다.

```bash
# 상자 안에서
cd /home/dev/ws
colcon build --symlink-install
source install/setup.bash
```

또는 내 컴퓨터에서 한 줄로:

```bash
./run.sh build-ws
```

`source install/setup.bash`는 **새 터미널을 열 때마다** 쳐야 합니다.
"방금 빌드한 걸 쓰겠다"고 알려주는 명령입니다. 안 치면 방금 만든 패키지를
못 찾는다고 합니다.

빌드하다 컴퓨터가 멈추면 메모리 부족입니다.

```bash
colcon build --parallel-workers 2
```

---

## 7. 일하는 방식

**코드는 내 컴퓨터에서 고치고, 실행만 상자 안에서 합니다.**

```
내 컴퓨터                          상자 안
~/rospider/ws/   ←── 같은 폴더 ──→  /home/dev/ws/
VSCode로 편집                      colcon build, ros2 launch
```

VSCode로 `~/rospider/ws`를 열어서 평소처럼 코딩하세요. 저장하면 상자 안에도
바로 반영됩니다. 터미널만 상자 안 걸 쓰면 됩니다.

터미널은 보통 여러 개 띄웁니다. 시뮬레이터 하나, 로봇 노드 하나, 명령 치는 거 하나.
**새 터미널마다** `./run.sh shell` 로 들어가고 `source install/setup.bash` 를 칩니다.

---

## 8. 자주 쓰는 명령

### 컨테이너

| 명령 | 뜻 |
| --- | --- |
| `./run.sh build` | 상자 만들기 (처음 한 번) |
| `./run.sh shell` | 상자 안으로 들어가기 |
| `./run.sh build-ws` | 코드 빌드 |
| `./run.sh down` | 상자 끄기 |

### ROS

| 명령 | 뜻 |
| --- | --- |
| `ros2 node list` | 지금 돌고 있는 노드 목록 |
| `ros2 topic list` | 오가는 메시지 통로 목록 |
| `ros2 topic echo /토픽이름` | 그 통로에 뭐가 흐르는지 보기 |
| `ros2 topic hz /토픽이름` | 초당 몇 번 오는지 |
| `ros2 launch 패키지 파일.launch.py` | 여러 노드를 한 번에 실행 |
| `ros2 run 패키지 노드` | 노드 하나만 실행 |
| `rqt_graph` | 노드끼리 연결 관계를 그림으로 |

**뭔가 안 될 때는 `ros2 topic list` 부터 치세요.** 있어야 할 토픽이 없으면
그 노드가 안 떠 있는 겁니다.

---

## 9. 막힐 때

| 증상 | 해결 |
| --- | --- |
| `permission denied` (도커) | 로그아웃 후 재로그인했는지 확인 |
| 창이 안 뜸 | 내 컴퓨터에서 `xhost +local:docker` |
| `package not found` | `source install/setup.bash` 했는지 확인 |
| 빌드하다 컴퓨터 멈춤 | `colcon build --parallel-workers 2` |
| Gazebo가 너무 느림 | GPU 없으면 정상. `LIBGL_ALWAYS_SOFTWARE=1` |
| 다 꼬였음 | `./run.sh down` 후 `./run.sh build`. 코드는 안 없어짐 |

에러 메시지는 **맨 아래 줄이 아니라 처음 빨간 줄**을 보세요.
그 아래는 대부분 연쇄 반응입니다.

물어볼 때는 이 세 개를 같이 주세요.

1. 무슨 명령을 쳤는지
2. 에러 메시지 전체 (스크린샷 말고 텍스트로)
3. 상자 안인지 밖인지

---

## 10. 더 읽을 것

다 읽을 필요 없습니다. 필요할 때 찾아보세요.

| 문서 | 언제 |
| --- | --- |
| [CONTRIBUTING.md](CONTRIBUTING.md) | 브랜치 만들고 PR 올릴 때 |
| [docs/2-우리가한것/실행방법/ko/SETUP.md](docs/2-우리가한것/실행방법/ko/SETUP.md) | 설치가 더 자세히 필요할 때 |
| [docs/3-사실과출처/프로젝트개요.md](docs/3-사실과출처/프로젝트개요.md) | 프로젝트 전체 그림 |
| [docs/4-메모/03-scenario.md](docs/4-메모/03-scenario.md) | 젠가 태스크가 왜 어려운지 |
| [docs/4-메모/05-simulation.md](docs/4-메모/05-simulation.md) | 시뮬레이터 관련 문제 |
| [docs/4-메모/06-roadmap.md](docs/4-메모/06-roadmap.md) | 일정과 마일스톤 |

외부 자료 중에는 ROS 2 공식 튜토리얼의 **Beginner: CLI Tools** 챕터가 제일 낫습니다.
2~3시간이면 감이 옵니다.

---

## 11. 첫 주에 해볼 것

- [ ] 도커 설치하고 `hello-world` 띄우기
- [ ] `./run.sh build` 로 상자 만들기
- [ ] `./run.sh shell` 로 들어가서 `rviz2` 띄우기
- [ ] `ros2 topic list` 쳐보기
- [ ] 저장소 구조 훑어보기 (`ws/src/` 안에 뭐가 있는지)
- [ ] [CONTRIBUTING.md](CONTRIBUTING.md) 읽고 연습용 브랜치로 PR 한 번 올려보기

여기까지 되면 개발 시작할 준비가 끝난 겁니다.
