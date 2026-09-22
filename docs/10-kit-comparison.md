---
id: doc-kit-comparison
title: 키트 등급 비교
type: design
status: active
updated: 2026-09-20
tags: [rospider, kit, price, purchase]
related: [doc-hardware, doc-controller-comparison, doc-localization-plan, doc-roadmap, doc-m0-brief, adr-0004]
---

# 10. 키트 등급 비교

등급이 올라갈수록 **강의에 넣을 수 있는 장이 늘어난다.** 로봇 본체는 같고 카메라와 음성
모듈만 바뀐다. Starter에서 Ultimate까지 차이는 200달러인데, 이 200달러가 위키 11장 중
**4개 장(4·8 일부·9·11 일부)의 실습 가능 여부**를 가른다.

**권고: Ultimate.**

조회일 2026-09-19. 가격은 USD, [Hiwonder 공식 상점](https://www.hiwonder.com/products/rospider) 표시가.
배송비·관세·부가세 제외.

---

## 1. 등급별 기대효과

| 키트 | 기본가 | 추가되는 것 | 강의에 생기는 것 |
| --- | ---: | --- | --- |
| Starter | 799.99 | 단안 USB 카메라 | 보행·LiDAR·SLAM·2D 비전까지. 4.2 단안 절 |
| Standard | 899.99 | 뎁스카메라 (단안 대체) | **4.1 뎁스카메라, 8.5~8.9 3D 비전 파지** — 이 로봇의 대표 장면 |
| Advanced | 959.99 | + 음성 박스 | **9장 음성 제어**, 11장 음성 연계 절 |
| Ultimate | 999.99 | 6마이크 어레이 (음성 박스 대체) | **9.3 6마이크 설정**(위키가 "Must Read"로 표시), 음원 방향 추정 |

- Standard의 +100달러가 가장 값이 크다. 팔과 3D 비전이 없으면 이 로봇을 쓸 이유가 약해진다
- Ultimate의 +40달러는 9.3 한 절과 음원 방향 장면을 산다. 대신 **음성 박스 절은 못 찍는다**
- 어느 등급도 전 절을 덮지 못한다. 단안 카메라 절(4.2)과 음성 박스 절은 서로 다른 등급에만 있다

장 구성은 [12-localization-plan](12-localization-plan.md) 참조.

---

## 2. 구성 차이

포장 목록 이미지 4장을 판독한 결과다
([Starter](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_e0567c70-776f-4409-ab16-bbe1c07b2df0.jpg) ·
[Standard](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4cfa448d-73e0-46f0-91b9-acb6d4ee928b.jpg) ·
[Advanced](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4f1fecbe-5e48-4342-bbdd-e29a6fe5aaf5.jpg) ·
[Ultimate](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_78acd22d-1c88-47c9-8ae5-f83f2b4daf2d.jpg)).

| 품목 | Starter | Standard | Advanced | Ultimate |
| --- | :---: | :---: | :---: | :---: |
| 단안 USB 카메라 | ● | – | – | – |
| 뎁스카메라 (Aurora930 Pro로 판독) | – | ● | ● | ● |
| 음성 박스 (WonderEcho Pro로 판독) | – | – | ● | – |
| 6마이크 어레이 (iFLYTEK) | – | – | – | ● |

나머지(본체·팔·LiDAR·게임패드·배터리·공구)는 네 이미지가 같다. 다만 **본체 그림이 4장 모두
동일한 렌더**라, 팔과 LiDAR가 전 등급 공통인지는 이미지로 확정할 수 없다. 등급 간 가격 차가
100/60/40달러뿐이라 공통으로 **추정**한다. LiDAR 단품만 99.99달러다.

---

## 3. 미확인과 문의

| 물을 것 | 왜 필요한가 | 누구에게 |
| --- | --- | --- |
| 팔·LiDAR·배터리가 전 등급 공통인지 | 아니면 등급 선택이 완전히 달라진다 | Hiwonder |
| Ultimate에 음성 박스도 들어가는지 | 들어가면 9장 전 절을 덮는다 | Hiwonder |
| 음성 박스 단품 판매가 | Ultimate + 단품으로 전 절 커버 가능한지 | Hiwonder |
| "Without Controller" 포함물 (SSD·팬·전원 케이블) | 보유 Dev Kit 활용안의 전제 | Hiwonder |
| 튜토리얼 번역·영상화 허락 | 우리 산출물 전체의 전제 | Hiwonder |
| 살 등급·대수·결제 주체 | 발주 | 로보시지 |

컨트롤러 관련 문의와 영문 문안은 [11-controller-comparison](11-controller-comparison.md) 4절에 모았다.

---

## 4. 근거

- 가격: 상품 JSON(`/products/rospider.js`) 변형 24개. 값은 "키트 기본가 + 컨트롤러 추가금"의
  단순 합으로 딱 맞는다 → 등급과 컨트롤러는 따로 정하면 된다
- 단품가(상점 `/products.json`): 뎁스카메라 149.99, 6마이크 109.99~129.99, LiDAR 99.99,
  단안 카메라 18.99~20.99. 음성 박스(WonderEcho Pro) 단품은 목록에 없다
  (이름이 비슷한 "WonderEcho" 23.99는 별개 모듈)
- 위키 1장: 6마이크는 "optional hardware component", 배선 절은 "Skip this interface if the
  purchased package does not include the relevant modules"
- 상품 사양표: 무게 "3.2 KG (Ultimate Kit)" — 다른 등급 무게는 비공개
