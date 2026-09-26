---
id: guide-remote-ko
title: 원격으로 화면 보기 (한국어)
type: guide
status: active
updated: 2026-09-26
tags: [remote, vnc, novnc, ssh]
related: [guide-setup-ko, guide-remote-en, guide-simulation-ko, index-tools]
---

# 원격으로 서버 화면 보기 (한국어)

> English version: [docs/2-우리가한것/실행방법/en/REMOTE.md](../en/REMOTE.md)
> 두 문서는 내용이 같아야 한다. 한쪽만 고치지 말 것.

**브라우저 주소 하나로 서버의 데스크톱을 그대로 본다.** 노트북에는 아무것도 설치하지 않는다.

```
http://<서버주소>:6080/go.html
```

Gazebo·RViz·Isaac Sim처럼 GPU로 그리는 창을 원격에서 만질 때 쓴다.

---

## 왜 이 방식인가

| 방식 | 문제 |
| --- | --- |
| `ssh -X` (X11 포워딩) | GL 명령이 네트워크를 타서 Gazebo는 사실상 못 쓴다 |
| VNC 클라이언트 설치 | 윈도우에서 포트 예약·DLL 충돌·유료 계정 벽에 걸렸다 (아래 "막힌 곳") |
| **noVNC (이 문서)** | 서버에서 렌더링하고 **픽셀만** 보낸다. 클라이언트는 브라우저면 끝 |

그리는 일은 서버 GPU가 하고 화면만 넘어오므로 3D가 제대로 돈다.

---

## 처음 한 번만

서버에서:

```bash
sudo apt install -y x11vnc      # 이것만 sudo가 필요하다
x11vnc -storepasswd             # VNC 비밀번호 설정 (~/.vnc/passwd)

python3 -m pip install --user websockify
git clone --depth 1 https://github.com/novnc/noVNC.git ~/novnc
```

아래 편의 파일도 한 번 만들어 둔다 (주소를 매번 치지 않아도 된다).

```bash
cat > ~/novnc/go.html <<'HTML'
<!doctype html>
<meta charset="utf-8">
<title>ROSpider 원격 화면</title>
<script>
  const host = location.hostname, port = location.port || 6080;
  location.replace(`vnc.html?host=${host}&port=${port}&autoconnect=1&resize=scale&quality=6&compression=2`);
</script>
HTML
```

---

## 쓸 때

```bash
cd ~/rospider
./tools/remote_view.sh start          # x11vnc (화면 :0 → 5900)
BIND=<서버주소> ./tools/novnc.sh start # 브라우저용 프록시 (6080)
```

`BIND`를 주지 않으면 기본값이 쓰인다. **일반 LAN에는 열리지 않는다** — Tailscale 같은
암호화 오버레이 주소에만 연다.

브라우저에서:

```
http://<서버주소>:6080/go.html
```

비밀번호는 `x11vnc -storepasswd`로 정한 것이다.

끝낼 때:

```bash
./tools/novnc.sh stop
./tools/remote_view.sh stop
```

---

## 화면이 잘릴 때

서버가 4K(3840×2160)면 브라우저 창보다 커서 잘린다. `go.html`은 `resize=scale`을 붙여
**세로를 창에 맞추고 가로에 여백**을 준다. 직접 주소를 칠 때는 이렇게 쓴다.

```
http://<서버주소>:6080/vnc.html?host=<서버주소>&port=6080&autoconnect=1&resize=scale
```

왼쪽 가장자리 탭 → Settings → Scaling Mode에서도 바꿀 수 있다.

- **Local Scaling** — 비율을 지키며 창에 맞춘다 (권장)
- **Remote Resizing** — 서버 해상도를 창에 맞추려 시도한다. 여백이 없어지지만 늘 되지는 않는다

글씨가 너무 작으면 서버 해상도를 낮추는 방법도 있다. 되돌리기도 쉽다.

```bash
DISPLAY=:0 xrandr --output DP-0 --mode 1920x1080     # 되돌리기: --mode 3840x2160
```

---

## 알아 둘 것

- **물리 화면을 공유한다.** PC 앞에 사람이 있으면 같은 화면을 보고 마우스가 겹친다
- **강의 영상은 이걸로 찍지 말 것.** 압축된 픽셀이라 화질이 떨어진다.
  녹화는 서버에서 직접 하고 파일만 가져오는 편이 낫다
- 데이터만 볼 거면 화면을 통째로 옮길 이유가 없다. 토픽·카메라는 웹 도구가 가볍다

---

## 막힌 곳

실제로 겪은 것만 적는다.

| # | 증상 | 원인 | 해결 |
| --- | --- | --- | --- |
| 1 | `ssh -L`이 `bind [127.0.0.1]:5900: Permission denied`로 실패 | **노트북 쪽** 포트가 막혀 있다. 윈도우가 Hyper-V/WSL용으로 예약한 대역이면 이렇게 난다 | 노트북 쪽 포트만 바꾼다: `ssh -L 15900:localhost:5900 ...` → 뷰어는 `localhost:15900` |
| 2 | 터널 명령을 넣었는데 노트북에서 안 보인다 | 그 명령을 **서버 안에서** 실행했다. 서버가 자기 자신에게 터널을 판 셈이다 | `ssh -L`은 반드시 **노트북 터미널**에서 친다 |
| 3 | VNC 클라이언트가 `nvspcap64.dll ... 0xc0000428`로 실행 실패 | NVIDIA 오버레이(ShadowPlay) DLL의 서명 검증 실패. 드라이버가 아니라 NVIDIA App 쪽이다 | NVIDIA App에서 게임 내 오버레이 끄기. 또는 클라이언트를 안 쓰는 이 문서 방식으로 |
| 4 | RealVNC가 계정 로그인을 요구한다 | Connect는 클라우드 제품이라 계정이 필요하다. 무료 등급은 비상업적·기기 3대 제한 | 브라우저(noVNC)나 TigerVNC 같은 오픈소스 클라이언트를 쓴다 |
| 5 | 화면이 잘린다 | 서버 해상도가 창보다 크다 | `resize=scale` (위 참조) |
| 6 | `pkill -f`로 정리하려다 명령이 통째로 죽는다 (exit 137) | 패턴이 자기 자신의 명령줄까지 잡는다 | 정리는 `tools/*.sh` 스크립트로 한다. PID 파일이나 겹치지 않는 패턴을 쓴다 |
| 7 | 접속은 되는데 화면이 까맣다 | 서버 모니터가 절전(DPMS Off)·화면 보호기 상태다. VNC는 그 검은 화면을 그대로 보낸다 | 서버에서 `DISPLAY=:0 xset dpms force on` (잠겨 있으면 브라우저 화면에서 비밀번호로 푼다) |
| 8 | 웹 화면은 뜨는데 "서버에 연결하지 못했습니다" | noVNC 프록시가 VNC를 `<서버주소>:5900`으로 찾는데, x11vnc는 이 PC 안(localhost)에서만 받는다 (`/tmp/novnc.log`: `Connection refused`) | 프록시 대상을 `127.0.0.1:5900`으로 (`tools/novnc.sh`). x11vnc를 밖으로 열 필요가 없다 — `BIND`를 주면 IPv6 전체(`[::]`)에도 같이 열렸다 |

---

## 관련 문서

- [환경 구축](SETUP.md) — 컨테이너와 개발 환경
- [시뮬레이션 올리기](SIMULATION.md) — 이 화면으로 볼 대상
- [tools/](../../../../tools/) — `remote_view.sh`, `novnc.sh`
