---
id: doc-kit-comparison
title: 키트 등급 비교
type: design
status: active
updated: 2026-09-19
tags: [rospider, kit, price, purchase]
related: [doc-hardware, doc-controller-comparison, doc-localization-plan, doc-roadmap, adr-0004]
---

# 10. 키트 등급 비교

공식 포장 목록 이미지 4장에서 보이는 키트 간 차이는 **카메라와 음성 모듈뿐이다.**
팔과 LiDAR가 모든 키트에 공통인지는 이미지로 확정할 수 없어 추정으로 둔다.
가격은 "키트 기본가 + 컨트롤러 추가금"의 단순 합이라 둘을 따로 정하면 된다.
공식 튜토리얼을 따라하려면 뎁스카메라와 음성 모듈이 모두 있어야 하므로
**Advanced 이상이 필요하고, 권고는 Ultimate다 (추정).**

조회일 2026-09-19. 가격은 USD, Hiwonder 공식 상점 표시가. 배송비·관세·부가세 제외.

---

## 1. 출처

| 무엇 | 출처 |
| --- | --- |
| 변형별 가격 24개 | [상품 페이지](https://www.hiwonder.com/products/rospider)의 Shopify 상품 JSON (`/products/rospider.js`) |
| 키트별 포장 목록 | 같은 상품 미디어의 "Starter / Standard / Advanced / Ultimate Kit Packing List" 이미지 4장 |
| 사양표 | 상품 설명 본문 "Specification Parameters" |
| 옵션 모듈 언급 | 공식 위키 [1장 User Manual](https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/1_ROSpider_User_Manual.html) |
| 부품 단품 가격 | 상점 전체 상품 JSON (`/products.json`, 282개 상품) |

포장 목록 이미지 URL:
[Starter](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_e0567c70-776f-4409-ab16-bbe1c07b2df0.jpg) ·
[Standard](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4cfa448d-73e0-46f0-91b9-acb6d4ee928b.jpg) ·
[Advanced](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4f1fecbe-5e48-4342-bbdd-e29a6fe5aaf5.jpg) ·
[Ultimate](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_78acd22d-1c88-47c9-8ae5-f83f2b4daf2d.jpg)

---

## 2. 가격표

| 키트 \ 컨트롤러 | 없음 | RPi 5 8GB | Jetson Nano 4GB | Orin Nano Super 8GB | Orin NX Super 8GB | Orin NX Super 16GB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Starter | 799.99 | 1,089.99 | 1,159.99 | 1,399.99 | 1,699.99 | 2,249.99 |
| Standard | 899.99 | 1,189.99 | 1,259.99 | 1,499.99 | 1,799.99 | 2,349.99 |
| Advanced | 959.99 | 1,249.99 | 1,319.99 | 1,559.99 | 1,859.99 | 2,409.99 |
| Ultimate | 999.99 | 1,289.99 | 1,359.99 | 1,599.99 | 1,899.99 | 2,449.99 |

조회 시점에 24개 변형 모두 `available: true`였다.

### 가산 구조

24칸이 모두 아래 두 값의 합과 정확히 맞는다.

| 키트 | Starter 대비 | | 컨트롤러 | "없음" 대비 |
| --- | ---: | --- | --- | ---: |
| Standard | +100 | | RPi 5 8GB | +290 |
| Advanced | +160 | | Jetson Nano 4GB | +360 |
| Ultimate | +200 | | Orin Nano Super 8GB | +600 |
| | | | Orin NX Super 8GB | +900 |
| | | | Orin NX Super 16GB | +1,450 |

컨트롤러는 [11-controller-comparison](11-controller-comparison.md)에서 따로 비교한다.

---

## 3. 구성 차이

### 포장 목록 이미지 판독

| 품목 | Starter | Standard | Advanced | Ultimate |
| --- | :---: | :---: | :---: | :---: |
| 단안 USB 카메라 + 브래킷 + USB 케이블 | ● | – | – | – |
| 뎁스카메라 + 장착판 + 케이블 | – | ● | ● | ● |
| 음성 박스 (스피커 그릴형) + USB-C 케이블 | – | – | ● | – |
| 6마이크 원형 어레이 (iFLYTEK 로고) + USB-C 케이블 | – | – | – | ● |

네 이미지에 공통으로 보이는 것은 다음과 같다. 본체 렌더(팔 포함), 무선 게임패드와 수신기,
전원 어댑터, 연결 케이블 9가닥, 서보 혼 2개, 카드리더로 보이는 소형 부품, 케이블 타이,
인식용 그림 카드, 태그 카드 3장, 빨간 큐브, 나사와 드라이버.

**판독의 한계**

- 이미지에 품목 이름이 적혀 있지 않다. 뎁스카메라를 Aurora930 Pro로, 음성 박스를
  WonderEcho Pro로 본 것은 외형과 사양표 명칭을 맞춘 판독이다
- **본체 렌더는 네 이미지 모두 같은 그림이다.** 팔, LiDAR, 컨트롤러 확장보드, 배터리가
  모든 키트에 들어가는지는 이 이미지로 확정할 수 없다

### 가격 차로 본 역산 (추정)

| 구간 | 가격 차 | 바뀌는 품목 | 단품가 (Hiwonder 상점) | 해석 |
| --- | ---: | --- | --- | --- |
| Starter → Standard | +100 | 단안 → 뎁스카메라 | Aurora930 Pro 149.99, USB 광각 카메라 18.99~20.99 | 단품 차(약 129~131)보다 싸다. 번들 할인으로 추정 |
| Standard → Advanced | +60 | 음성 박스 추가 | WonderEcho Pro 단품은 상점 목록에 없음 | 미확인 |
| Advanced → Ultimate | +40 | 음성 박스 → 6마이크 어레이 | iFLYTEK 6마이크 109.99 / 129.99 | 음성 박스 번들 단가 약 70으로 역산되나 근거 약함 |

LiDAR(STL-19P D500 단품 99.99)나 팔(서보 6개)이 일부 키트에서 빠진다면 키트 간 가격 차가
이보다 커야 한다. 그래서 **팔과 LiDAR는 네 키트 공통으로 추정**한다. 확정은 문의로 받는다.

상점의 "WonderEcho" 단품(23.99)은 이름이 비슷한 별개 모듈이다. WonderEcho Pro가 아니다.

### 매뉴얼 근거

- 위키 1장 1.2.3.5: "This module is an optional hardware component." → 6마이크 어레이는 옵션 모듈
- 위키 1장 배선 절: "Skip this interface if the purchased package does not include the
  relevant modules." → 모듈 구성이 구매 패키지마다 다르다는 전제
- 같은 절: "the Jetson Orin Nano controller in the flagship edition" → 배선도 기준이
  최상위판. flagship edition이 Ultimate를 뜻하는지는 미확인
- 위키 4장이 Aurora 뎁스카메라와 단안 USB 카메라 강좌를 따로 둔다 → Starter 사용자 고려
- 위키 9장: "For robots with the WonderEcho Pro" → 음성 모듈이 두 종류
- 상품 사양표 "3.2 KG (Ultimate Kit)" → 다른 키트의 무게는 공시되지 않음

---

## 4. 튜토리얼 커버리지 (추정)

장 구성은 [12-localization-plan](12-localization-plan.md) 참조.

| 장·절 | 필요 모듈 | Starter | Standard | Advanced | Ultimate |
| --- | --- | :---: | :---: | :---: | :---: |
| 1, 2, 3, 5 | 본체, LiDAR | ○ | ○ | ○ | ○ |
| 4.1 뎁스카메라 | 뎁스카메라 | × | ○ | ○ | ○ |
| 4.2 단안 카메라 | 단안 카메라 | ○ | × | × | × |
| 6, 7 (OpenCV, ML) | 카메라 | 어느 카메라 기준인지 미확인 | | | |
| 8.5~8.9 3D 비전 | 뎁스카메라 + 팔 | × | ○ | ○ | ○ |
| 9 음성 | 음성 모듈 | × | × | ○ (9.3 제외) | ○ |
| 9.3 6마이크 설정 | 6마이크 어레이 | × | × | × | ○ |
| 11 대형 모델 | 일부 절에 음성 모듈 | 절별 확인 미완 | | | |

**어느 키트도 전 절을 덮지 못한다.** 단안 카메라 절(4.2)과 WonderEcho Pro 절은 각각
다른 키트에만 해당한다. 공통 경로인 뎁스카메라 + 음성 모듈을 갖춘 Advanced 또는
Ultimate가 따라하기 목표에 맞는다.

---

## 5. 권고 (제안)

| 안 | 키트 기본가 | 얻는 것 | 잃는 것 |
| --- | ---: | --- | --- |
| **Ultimate** | 999.99 | 6마이크 필수 절(9.3), 사양표 기준 모델(3.2kg) | WonderEcho Pro 절 |
| Advanced | 959.99 | 40 저렴 | 9.3 |
| Standard 이하 | ≤ 899.99 | – | 9장 음성 전체 |

**Ultimate를 권고한다.** 40을 더 내고 6마이크 경로를 얻는다. WonderEcho Pro 절까지
강의에 넣어야 하면 음성 박스 단품 구매를 문의한다. 컨트롤러 선택과는 독립이다.

---

## 6. 미확인

| 항목 | 누구에게 |
| --- | --- |
| 팔·LiDAR·확장보드·배터리가 네 키트 공통인지 | Hiwonder |
| Ultimate에 WonderEcho Pro도 들어가는지 | Hiwonder |
| WonderEcho Pro 단품 판매 여부와 가격 | Hiwonder |
| "Without Controller"에 무엇이 들어가는지 (SSD, 팬, 전원 케이블) | Hiwonder |
| 6장·7장이 어느 카메라 기준인지 | 위키 본문 확인 (우리) |
| 11장 절별 필요 모듈 | 위키 본문 확인 (우리) |
| 우리가 살 키트 등급·대수·결제 주체 | 로보시지 |

---

## 7. 문의 문안 (초안)

### Hiwonder (영문)

```text
Subject: ROSpider – kit contents, "Without Controller" option, and tutorial usage

Hello Hiwonder team,

We are evaluating ROSpider (https://www.hiwonder.com/products/rospider) for a
Korean-language robotics education program. Could you confirm the following?

1. Do all four kits (Starter / Standard / Advanced / Ultimate) include the 6DOF
   arm, the STL-19P D500 LiDAR, the STM32 sub-controller, the expansion board and
   the 11.1V battery? The packing-list images use the same robot render for all kits.
2. Does the Ultimate Kit include the WonderEcho Pro in addition to the
   6-microphone array, or only the array?
3. Is the WonderEcho Pro sold separately? If so, at what price?
4. For the "Without Controller" option, what exactly is included
   (SSD, cooling fan, power cable to the controller, mounting parts)?
5. We already own two NVIDIA Jetson Orin Nano Developer Kits (reference carrier
   board). Can they be mounted and powered in ROSpider as-is? Is the controller
   in your "With Jetson Orin Nano Super" option an NVIDIA developer kit, or a
   module on your own carrier board?
6. Will you provide the ROSpider system image (Jetson Orin Nano version) to
   "Without Controller" buyers? Which JetPack / L4T version is it based on, and
   does it support Super mode (MAXN SUPER)? Can it be written to an NVMe SSD on
   the NVIDIA reference carrier?
7. We plan to translate the official tutorials into Korean and produce lecture
   videos for a partner company. Do we need written permission, and are there
   conditions on redistribution?
8. Shipping to Korea, lead time, and any education or volume discount.

Thank you.
```

### 로보시지 (한국어)

```text
제목: ROSpider 구매 사양 확인 요청

1. 구매(예정) 키트 등급, 컨트롤러 옵션, 대수
2. 주문·결제 주체와 예산 상한
3. 실기체 도착 예정일 (기존에 들은 10월 2주차가 유지되는지)
4. 포스코이엔씨에 제공할 결과물의 형식, 납기, 검수 기준
5. Hiwonder 자료의 번역·영상화 허락을 누가 받는지

명기팀은 Jetson Orin Nano Developer Kit 2대를 보유하고 있어
"Without Controller" 구매안도 검토 중입니다 (11-controller-comparison 참조).
```

---

## 관련 문서

- [02-hardware](02-hardware.md) — 로봇 사양
- [11-controller-comparison](11-controller-comparison.md) — 컨트롤러 비교
- [12-localization-plan](12-localization-plan.md) — 튜토리얼 목차와 한국어화 계획
- [06-roadmap](06-roadmap.md) — 9/22 미팅(M0)
- [ADR-0004](decisions/ADR-0004-education-materials-pivot.md) — 방향 전환
