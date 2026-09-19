---
id: doc-controller-comparison
title: 컨트롤러 비교
type: design
status: active
updated: 2026-09-19
tags: [jetson, raspberry-pi, controller, purchase]
related: [doc-hardware, doc-kit-comparison, doc-localization-plan, doc-roadmap, adr-0004]
---

# 11. 컨트롤러 비교

우리 목표(따라하기·한국어화·강의)에는 **Orin Nano Super 8GB 계열이 맞다.** 공식 위키가
Jetson Orin을 기준으로 쓰였기 때문이다. 이미 보유한 Orin Nano Developer Kit 2대를 쓰면
로봇 1대당 600을 아낀다. 단, **Hiwonder 시스템 이미지를 따로 받을 수 있어야** 성립한다.
이미지 제공 여부는 미확인이다.

조회일 2026-09-19. 가격은 USD.

---

## 1. 사양 비교

| 항목 | RPi 5 8GB | Jetson Nano 4GB | Orin Nano Super 8GB | Orin NX Super 8GB | Orin NX Super 16GB |
| --- | --- | --- | --- | --- | --- |
| CPU | Cortex-A76 4코어 2.4GHz | Cortex-A57 4코어 | A78AE 6코어 1.7GHz | A78AE 6코어 2.0GHz | A78AE 8코어 2.0GHz |
| GPU | VideoCore VII | Maxwell 128코어 | Ampere 1024코어, 텐서코어 32 | Ampere (코어 수 미확인) | Ampere (코어 수 미확인) |
| AI 연산 | 공식 수치 없음. CUDA 불가 | 472 GFLOPS | 67 TOPS (sparse) / 33 (dense) | 117 TOPS / 58 | 157 TOPS / 78 |
| 메모리 | 8GB LPDDR4X-4267 | 4GB 64bit LPDDR4 | 8GB 128bit LPDDR5 | 8GB | 16GB |
| 메모리 대역폭 | 공식 수치 없음 | 25.6 GB/s | 102 GB/s | 102 GB/s | 102 GB/s |
| 가용 RAM | 미확인 | 미확인 | 미확인 | 미확인 | 미확인 |
| 저장장치 (Hiwonder 번들) | 64GB TF 카드 | 64GB TF 카드 | 128GB SSD | 128GB SSD | 128GB SSD |
| 전력 모드 | 5V/5A USB-C PD 전원 | 5W – 10W | 7 / 15 / 25W / MAXN SUPER | 10 / 15 / 20 / 40W / MAXN SUPER | 10 / 15 / 25 / 40W / MAXN SUPER |
| 발열 | 미확인 | 미확인 | 미확인 | 미확인 | 미확인 |
| 호스트 Python (위키 11장 표) | 3.11 (도커 사용 시 3.8) | 3.6 | 3.10 | 3.10 (추정, Orin 공용) | 3.10 (추정, Orin 공용) |
| **Hiwonder 추가금** | **+290** | **+360** | **+600** | **+900** | **+1,450** |
| 소매가 (제조사 공식) | 175 (아래 주 1) | 미확인 | 249 (2024-12 발표가, 아래 주 2) | 미확인 | 미확인 |

**가용 RAM과 발열은 공개 자료가 없다.** Jetson은 CPU와 GPU가 메모리를 나눠 쓴다.
OS와 ROS를 띄운 뒤 남는 양은 실기체에서 `free -h`로 잰다. 발열도 실측 항목이다.
배터리 시간은 Hiwonder가 컨트롤러 구분 없이 60분으로만 공시한다.

주 1. RPi 5 8GB는 2025-12-01 공지에서 80 → 95로 올랐다. 이후 2026-02-02 +30,
2026-04-01 +50을 더하면 175다. 같은 방식으로 16GB는 305가 되고,
공식 상품 페이지 표시가 305와 맞는다. 8GB 표시가는 상품 페이지에서 직접 보지 못했다.

주 2. NVIDIA가 2024-12에 499에서 249로 내렸다고 발표한 가격이다. 현재 판매가는 미확인이다.

### 출처

- Orin 계열 수치: [NVIDIA JetPack 6.2 Super Mode 블로그](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules/)의 비교표.
  [Orin 제품 페이지](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/)
  요약과 일부 수치가 달라 블로그 표를 따랐다. NX의 GPU 코어 수는 두 출처가 엇갈려 미확인으로 뒀다
- Orin Nano Super 개발자 키트: [NVIDIA 제품 페이지](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/),
  [개발자 블로그](https://developer.nvidia.com/blog/nvidia-jetson-orin-nano-developer-kit-gets-a-super-boost/)
- Jetson Nano: [NVIDIA Jetson Nano 페이지](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-nano/product-development/)
- RPi 5: [제품 페이지](https://www.raspberrypi.com/products/raspberry-pi-5/),
  [2025-12 가격 공지](https://www.raspberrypi.com/news/1gb-raspberry-pi-5-now-available-at-45-and-memory-driven-price-rises/),
  [2026-02 공지](https://www.raspberrypi.com/news/more-memory-driven-price-rises/),
  [2026-04 공지](https://www.raspberrypi.com/news/a-new-3gb-raspberry-pi-4-for-83-75-and-more-memory-driven-price-increases/)
- Hiwonder 추가금·저장장치: [10-kit-comparison](10-kit-comparison.md), 상품 사양표
- 호스트 Python: 위키 [11장](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/11_Large_AI_Model_Course.html)의
  컨트롤러별 표 (`jetson_nano 3.6`, `jetson_orin 3.10`, `rpi5 3.11`, `rpi5_docker 3.8`)

---

## 2. 공식 자료와의 궁합

| 사실 | 근거 |
| --- | --- |
| 위키는 컨트롤러별로 3판이다: `jetson-orin-nano-version`, `jetson-nano-version`, `raspberry-pi-version` | docs.hiwonder.com 조회. NX 전용판은 404 |
| 세 판의 목차는 사실상 같다. Jetson Nano판만 5장에 "Preparation" 절이 하나 더 있다 | 목차 비교 |
| Orin판 본문은 Jetson Orin을 예시로 쓴다 ("This tutorial uses the Jetson Orin controller as an example") | 위키 11장 |
| 공개 GitHub 저장소 브랜치는 `Jetson_Nano_ROS2` 하나다 | `git ls-remote`, 커밋 `490080f` (2026-06-15) |
| 그 저장소의 팔 IK는 소스 없이 `.so`로만 있다. aarch64, CPython 3.10용 Cython 빌드다 | `file`, `readelf`, 문자열 조사 |

IK `.so`가 Python 3.10용이고 위키 표에서 Python 3.10은 Jetson Orin뿐이다.
이 바이너리가 Jetson Nano(3.6)나 RPi 5(3.11)에서 그대로 도는지는 미확인이다.
Python 3.10 arm64 환경에서의 import 시험은 중간에 멈춰 결과가 없다.

---

## 3. 목표별 기대효과

목표 정의는 [12-localization-plan](12-localization-plan.md) 참조.

| 컨트롤러 | 따라하기 | 한국어화 | 강의 |
| --- | --- | --- | --- |
| RPi 5 8GB | RPi판 위키가 있어 가능. CUDA가 없어 7장 ML과 11장 로컬 모델 절의 속도·가능 여부가 다를 수 있다 (추정) | 원문 예시가 Orin 기준이라 화면이 다를 수 있다 (추정) | 수강자가 재현하는 비용이 가장 낮다 |
| Jetson Nano 4GB | Nano판 위키가 있다. 호스트 Python 3.6이라 최신 라이브러리와 충돌 가능 (추정) | 위와 같음 | 구세대라 자료 수명이 짧을 수 있다 (추정) |
| **Orin Nano Super 8GB** | 원문 예시와 같은 컨트롤러다. 화면·절차 차이가 가장 적다 | 원문 스크린샷을 그대로 대조할 수 있다 | **보유 2대 중 1대는 로봇에, 1대는 녹화·번역 작업대로 쓸 수 있다** (제안) |
| Orin NX Super 8GB | Orin판 위키를 같이 쓴다 (추정) | Orin Nano와 같음 | 연산 여유는 로컬 LLM 절에 유리 (추정). 우리 목표에 필요한 근거는 없다 |
| Orin NX Super 16GB | 위와 같음 | 위와 같음 | Orin Nano Super보다 850 비싸다. 근거가 생기기 전에는 과잉 |

---

## 4. 보유 Orin Nano Developer Kit 2대

### Super 전환

NVIDIA는 기존 개발자 키트를 소프트웨어 업데이트만으로 Super로 바꿀 수 있다고 밝혔다.

> "All existing Jetson Orin Nano Developer kits in the marketplace can get this 'Super'
> increase in performance through a software update." — NVIDIA 제품 페이지

- **67 TOPS와 102 GB/s는 8GB 모듈의 Super 수치다.** 4GB 모듈은 Super에서 34 TOPS, 51 GB/s다
- NVIDIA는 개발자 키트가 8GB 모듈로 구성된다고 밝힌다. 그래도 **보유 2대의 모듈 용량은 실물로 확인해야 한다.**
  서드파티 캐리어에 4GB 모듈이 끼워진 제품일 수 있다
- 개발자 키트 블로그는 JetPack 6.1과 `sudo nvpmodel -m 2`로, JetPack 6.2 블로그는 양산 모듈까지
  넓혀 안내한다. 새 전력 모드는 새 플래시 설정(`jetson-orin-nano-devkit-super.conf`)에서만 쓸 수 있다
- NVIDIA 설치 가이드: UEFI 펌웨어가 36.0보다 오래됐으면 JetPack 6.x 업데이트 경로를 먼저 밟아야 한다

### 실물 확인 절차

```bash
free -h                         # 총 메모리로 8GB / 4GB 구분
cat /etc/nv_tegra_release       # L4T 버전
sudo nvpmodel -q                # 현재 전력 모드
```

UEFI 펌웨어 버전은 부팅 로고가 뜬 뒤 Esc를 연타해 설정 화면에서 본다 (NVIDIA 가이드).

### "Without Controller" 구매안 비용 비교

키트는 [10-kit-comparison](10-kit-comparison.md) 권고안인 Ultimate 기준이다.

| 안 | 1대 | 2대 | 비고 |
| --- | ---: | ---: | --- |
| A. Ultimate + Orin Nano Super 8GB | 1,599.99 | 3,199.98 | Hiwonder 이미지가 든 128GB SSD 포함 |
| **B. Ultimate + Without Controller + 보유 Dev Kit** | **999.99 + α** | **1,999.98 + 2α** | α = SSD, 굽기용 외장 케이스, 장착·전원 부품 |
| C. Ultimate + RPi 5 8GB | 1,289.99 | 2,579.98 | |
| D. Ultimate + Orin NX Super 16GB | 2,449.99 | 4,899.98 | |

- A 대비 B 절감액은 대당 **600 − α**다. α의 가격은 조회하지 않았다
- 위키 1장은 Orin 계열 이미지를 굽는 데 SSD와 "별도로 준비해야 하는" SSD 굽기 케이스가 필요하다고 적는다
- 로봇을 몇 대 사는지는 미확인이다
- 참고로 Hiwonder가 단품으로 파는 Orin Nano 8GB 개발 키트는 828.99부터다.
  로봇 번들 추가금 600이 더 싸다

### 리스크

| 리스크 | 영향 | 대응 |
| --- | --- | --- |
| **Hiwonder 시스템 이미지를 따로 받을 수 없다** | B안 불성립. 공개 GitHub에는 `Jetson_Nano_ROS2` 브랜치 코드뿐이다 | 구매 전 Hiwonder에 제공 여부 확인. 안 되면 A안 |
| 이미지의 L4T 버전과 보유 키트 펌웨어가 안 맞는다 (추정) | 부팅 실패 | 이미지의 JetPack 버전을 먼저 받고 펌웨어를 맞춘다 |
| 이미지가 Super 플래시 설정을 포함하지 않는다 (추정) | 67 TOPS가 아닌 기존 성능으로 동작 | 이미지 버전 확인 |
| 보유 키트가 4GB 모듈 | 34 TOPS, 51 GB/s | 위 실물 확인 절차 |
| NVIDIA 레퍼런스 캐리어가 로봇 몸체·확장보드와 안 맞는다 | 장착·전원 불가 | Hiwonder에 문의 (10번 문서 7절 5번) |
| 보유 키트를 로봇에 넣으면 다른 용도로 못 쓴다 | 작업대 부족 | 2대 중 1대만 로봇에 쓴다 |

---

## 5. 권고 (9/22 미팅 제안)

1. **1순위 B안**: Ultimate + Without Controller + 보유 Orin Nano Dev Kit.
   조건은 Hiwonder가 이미지 제공과 장착 호환을 확인해 주는 것이다
2. **조건 불충족 시 A안**: Ultimate + Orin Nano Super 8GB. 추가 600으로 이미지 문제가 사라진다
3. RPi 5, Jetson Nano, Orin NX는 권하지 않는다. 원문과 컨트롤러가 달라지거나 비용 근거가 없다

어느 안이든 보유 키트 1대는 번역·녹화 작업대로 남긴다.

---

## 관련 문서

- [02-hardware](02-hardware.md) — 로봇 사양
- [10-kit-comparison](10-kit-comparison.md) — 키트 등급, 문의 문안
- [12-localization-plan](12-localization-plan.md) — 튜토리얼 목차
- [06-roadmap](06-roadmap.md) — 9/22 미팅(M0)
- [ADR-0004](decisions/ADR-0004-education-materials-pivot.md) — 방향 전환
