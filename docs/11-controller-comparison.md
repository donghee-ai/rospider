---
id: doc-controller-comparison
title: 컨트롤러 비교
type: design
status: active
updated: 2026-09-20
tags: [jetson, raspberry-pi, controller, purchase]
related: [doc-hardware, doc-kit-comparison, doc-localization-plan, doc-roadmap, doc-m0-brief, adr-0004]
---

# 11. 컨트롤러 비교

**Orin Nano Super 8GB가 맞다.** 공식 위키 본문이 Jetson Orin을 예시로 쓰기 때문에
화면과 절차가 원문과 같고, 번역·녹화에서 다시 설명할 거리가 가장 적다.

우리는 이미 **Jetson Orin Nano Developer Kit 2대**를 갖고 있다. 이걸 쓰면 로봇 1대당
600달러를 아끼고, 남는 1대는 번역·녹화 작업대가 된다. 전제는 **Hiwonder 시스템 이미지를
따로 받을 수 있어야 한다**는 것이고, 이건 아직 확인되지 않았다.

조회일 2026-09-19. 가격은 USD.

---

## 1. 목표별 기대효과

목표는 따라하기 · 한국어화 · 강의 영상이다 ([01-overview](01-overview.md)).

| 컨트롤러 | 따라하기 | 한국어화·강의 | 판정 |
| --- | --- | --- | --- |
| RPi 5 8GB | RPi판 위키가 있어 전 장 진행 가능. CUDA가 없어 7장 ML·11장 로컬 모델의 속도는 미확인 | 원문 예시가 Orin이라 화면이 어긋나는 곳을 우리가 다시 찍어야 한다 | 차선 |
| Jetson Nano 4GB | Nano판 위키가 있다. 호스트 Python 3.6이라 최신 라이브러리 충돌 가능(추정) | 구세대라 강의 자료 수명이 짧다(추정) | 비권장 |
| **Orin Nano Super 8GB** | **위키 본문의 기준 컨트롤러.** 원문과 절차가 같다 | 스크린샷을 원문과 1:1로 대조. **보유 2대 활용 가능** | **권고** |
| Orin NX Super 8GB | Orin판 위키 공용(추정). 전용 위키판은 없다 | 연산 여유는 11장 로컬 모델에만 의미(추정) | 과잉 |

- 세 컨트롤러판 위키의 목차는 사실상 같다. 따라할 수 있는 장이 컨트롤러 때문에 줄지는 않는다
- 위키 11장은 컨트롤러별 Python 버전을 명시한다: `jetson_nano 3.6`, `jetson_orin 3.10`, `rpi5 3.11`
- 공개 GitHub 저장소는 `Jetson_Nano_ROS2` 브랜치 하나뿐이고, 팔 IK는 소스 없이 `.so`로만 있다.
  그 `.so`는 aarch64·Python 3.10 빌드라 Orin의 3.10과 맞는다. 다른 컨트롤러에서 그대로 도는지는 미확인
- Orin NX Super 16GB(추가금 1,450달러)는 근거가 없어 검토에서 뺀다

---

## 2. 사양

| 항목 | RPi 5 8GB | Jetson Nano 4GB | **Orin Nano Super 8GB** | Orin NX Super 8GB |
| --- | --- | --- | --- | --- |
| CPU | A76 4코어 2.4GHz | A57 4코어 | A78AE 6코어 1.7GHz | A78AE 6코어 2.0GHz |
| GPU | VideoCore VII (CUDA 불가) | Maxwell 128코어 | Ampere 1024코어 + 텐서코어 32 | Ampere (코어 수 미확인) |
| AI 연산 | 공식 수치 없음 | 472 GFLOPS | 67 TOPS (dense 33) | 117 TOPS (dense 58) |
| 메모리 | 8GB LPDDR4X-4267 | 4GB LPDDR4 | 8GB LPDDR5 | 8GB LPDDR5 |
| 대역폭 | 공식 수치 없음 | 25.6 GB/s | 102 GB/s | 102 GB/s |
| 저장 (Hiwonder 번들) | 64GB TF | 64GB TF | 128GB SSD | 128GB SSD |
| 전력 | 5V/5A USB-C PD | 5–10W | 7/15/25W, MAXN SUPER | 10/15/20/40W, MAXN SUPER |
| **Hiwonder 추가금** | **+290** | **+360** | **+600** | **+900** |
| 제조사 소매가 | 175 (주 1) | 미확인 | 249 (주 2) | 미확인 |

**가용 RAM과 발열은 공개 자료가 없다.** Jetson은 CPU와 GPU가 메모리를 나눠 쓴다.
실기체에서 `free -h`와 온도로 잰다. 배터리는 컨트롤러 구분 없이 60분으로만 공시돼 있다.

주 1. 공식 가격 공지 누적: 2025-12 80→95, 2026-02 +30, 2026-04 +50 = 175.
같은 계산으로 16GB는 305이고 공식 상품 페이지 표시가와 맞는다.
주 2. NVIDIA가 2024-12에 499→249로 내렸다고 발표한 값. 현재 판매가는 미확인.

출처: [JetPack 6.2 Super Mode 표](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules/) ·
[Orin Nano Super 키트](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/) ·
[Jetson Nano](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-nano/product-development/) ·
[RPi 5](https://www.raspberrypi.com/products/raspberry-pi-5/) ·
[위키 11장](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/11_Large_AI_Model_Course.html).
NX의 GPU 코어 수는 NVIDIA 제품 페이지와 블로그 표기가 엇갈려 미확인으로 뒀다.

---

## 3. 보유 Dev Kit을 쓸 것인가

### 비용 (Ultimate 기준, 1대)

| 안 | 비용 | 차이 |
| --- | ---: | --- |
| A. Ultimate + Orin Nano Super 8GB | 1,599.99 | 이미지가 든 128GB SSD 포함 |
| **B. Ultimate + Without Controller + 보유 Dev Kit** | **999.99 + α** | A보다 **600 − α** 절감 |

α는 NVMe SSD, SSD 굽기용 외장 케이스(위키가 "별도 준비"라고 명시), 장착·전원 부품이다.
가격은 조회하지 않았다. 로봇 대수는 미확인이다.

### 전제 확인

- NVIDIA: "All existing Jetson Orin Nano Developer kits in the marketplace can get this
  'Super' increase in performance through a software update"
- **67 TOPS·102 GB/s는 8GB 모듈 수치다.** 4GB 모듈은 Super에서도 34 TOPS·51 GB/s다.
  NVIDIA 개발자 키트는 8GB 모듈이지만, 보유 2대는 실물로 확인한다

```bash
free -h                     # 8GB / 4GB 구분
cat /etc/nv_tegra_release   # L4T 버전
sudo nvpmodel -q            # 전력 모드
```

UEFI 펌웨어가 36.0보다 오래됐으면 JetPack 6.x 업데이트 경로를 먼저 밟아야 한다(NVIDIA 가이드).
Super 전환은 개발자 키트 블로그가 JetPack 6.1 + `nvpmodel -m 2`로, JetPack 6.2 블로그가
양산 모듈까지 넓혀 안내한다. 새 전력 모드는 새 플래시 설정에서만 쓸 수 있다.

### 리스크

| 리스크 | 영향 | 대응 |
| --- | --- | --- |
| **Hiwonder 이미지를 따로 못 받는다** | B안 불성립 | 발주 전 확인. 안 되면 A안 |
| 이미지의 L4T와 보유 키트 펌웨어 불일치(추정) | 부팅 실패 | 이미지의 JetPack 버전 먼저 확인 |
| 이미지에 Super 플래시 설정이 없다(추정) | 67 TOPS가 안 나온다 | 위와 같음 |
| NVIDIA 레퍼런스 캐리어가 몸체·확장보드와 안 맞는다 | 장착 불가 | Hiwonder에 문의 |

---

## 4. Hiwonder 문의 문안 (초안)

```text
Subject: ROSpider – kit contents, "Without Controller" option, and tutorial usage

Hello Hiwonder team,

We are preparing a Korean-language education program based on ROSpider
(https://www.hiwonder.com/products/rospider). Could you confirm the following?

1. Do all four kits include the 6DOF arm, the STL-19P D500 LiDAR, the STM32
   sub-controller and the 11.1V battery? The packing-list images use the same
   robot render for all kits.
2. Does the Ultimate Kit include the WonderEcho Pro in addition to the
   6-microphone array? Is the WonderEcho Pro sold separately, and at what price?
3. For "Without Controller", what is included (SSD, cooling fan, power cable,
   mounting parts)?
4. We own two NVIDIA Jetson Orin Nano Developer Kits (reference carrier board).
   Can they be mounted and powered in ROSpider as-is? Is the controller in your
   "With Jetson Orin Nano Super" option an NVIDIA developer kit or a module on
   your own carrier?
5. Will you provide the ROSpider system image (Jetson Orin Nano version) to
   "Without Controller" buyers? Which JetPack / L4T version is it based on, does
   it support MAXN SUPER, and can it be written to an NVMe SSD on the NVIDIA
   reference carrier?
6. We plan to translate the official tutorials into Korean and produce lecture
   videos for a partner company. Do we need written permission, and are there
   conditions on redistribution?
7. Shipping to Korea, lead time, and any education or volume discount.

Thank you.
```

로보시지에는 등급·대수·결제 주체·도착일·납기를 묻는다 ([10-kit-comparison](10-kit-comparison.md) 3절).
