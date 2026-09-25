---
id: ref-product-pages
title: 상품·부품 페이지
type: reference
status: active
updated: 2026-09-25
tags: [price, spec, source]
related: [index-sources, doc-kit-comparison, doc-controller-comparison, doc-hardware, doc-facts, ref-hexapod-research, exp-0012]
---

# 상품·부품 페이지

**가격과 사양의 출처.** 조회일을 반드시 같이 적는다.

## 로봇

| 무엇 | 주소 | 조회일 | 여기서 얻은 값 |
| --- | --- | --- | --- |
| ROSpider 상품 | https://www.hiwonder.com/products/rospider | 2026-09-19 | 등급 4종 가격, 컨트롤러 추가금, 변형 24개 |
| 같은 페이지 사양표 | 위와 같음 | 2026-09-22 | "Product weight 3.2 KG (Ultimate Kit)", 18×35KG 버스 서보 |
| 상품 데이터(JSON) | `/products/rospider.js` | 2026-09-19 | 변형별 가격. 등급가 + 컨트롤러 추가금의 단순 합 |
| 설명 이미지: Kit Comparison | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/20_2ec1d45c-0c88-465f-8247-599749288089.jpg | 2026-09-25 | LiDAR 네 등급 모두 STL-19P D500, 카메라 Starter 단안·나머지 Aurora930 Pro |
| 설명 이미지: 치수도 | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/23_9e091d6f-2760-4c2a-b608-6fb70c047dba.jpg | 2026-09-25 | 높이 525, 팔 315, 폭 639×545·398, 몸체 223 mm, 그리퍼 개구 55·폭 96 mm |
| 설명 이미지: Aurora930 Pro | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/21____-2.jpg | 2026-09-25 | 640×400 @12 fps, 74×51°, 0.15~3 m, 8 mm@1 m, 3/7 mm@0.5/1 m, 기준선 40 mm |
| 설명 이미지: STM32 컨트롤러 | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/21____-7.jpg | 2026-09-25 | STM32F407VET6, 6축 IMU(칩 이름 없음), 7~14 V, 버스 서보 포트 6, 74HC126D |
| 설명 이미지: 배터리 | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/21____-8.jpg | 2026-09-25 | 11.1 V 6000 mAh 3C, 214 g, 79×64.5×23 mm |
| 설명 이미지: IK 보행 | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/15_83d777ad-6ea1-443f-9858-3d5c39fd165c.jpg | 2026-09-25 | 삼각·물결 보행, 6축 IMU 폐루프 자세 유지, 높이·무게중심 조절 |
| (다른 제품) ICBANQ ArmPi FPV | https://www.icbanq.com/P016228610 | 2026-09-25 | ROSpider가 아니라 데스크톱 팔 ArmPi FPV (6DOF, 7.5 V, 1.2 kg). 그리퍼 치수도가 ROSpider와 같다 (개구 55·폭 96 mm) — 같은 그리퍼로 **추정** |

## 포장 목록 이미지 (등급 차이 판독)

| 등급 | 이미지 |
| --- | --- |
| Starter | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_e0567c70-776f-4409-ab16-bbe1c07b2df0.jpg |
| Standard | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4cfa448d-73e0-46f0-91b9-acb6d4ee928b.jpg |
| Advanced | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_4f1fecbe-5e48-4342-bbdd-e29a6fe5aaf5.jpg |
| Ultimate | https://cdn.shopify.com/s/files/1/0084/2799/5187/files/SKU_78acd22d-1c88-47c9-8ae5-f83f2b4daf2d.jpg |

## 부품

| 부품 | 주소 | 여기서 얻은 값 |
| --- | --- | --- |
| ~~HX-35HM~~ → **HX-35H** 버스 서보 (다리 18축) | https://openelab.io/products/hx-35h-bus-servo (2026-09-24) | 52 g, 45.2×24.7×35 mm, 회전 25 · 정지 35 kg·cm, 0.18 s/60°. 예전에 적은 HX-35HM(71 g)은 다른 모델이었다 |
| HX-12H 버스 서보 (팔·그리퍼 일부) | https://openelab.io/products/hx-12h-bus-servo (2026-09-24) | 36.3 g, 12 kg·cm, 0.20 s/60° |
| 세 서보 공식 사양표 | https://www.hiwonder.com/products/hx-35h · /products/hts-20h · /products/hx-12h (2026-09-25, Specifications 탭) | 전류(무부하·정지), 정밀도 0.3°, 115200 bps, 커넥터, 포텐셔미터 — [하드웨어](하드웨어.md) '서보' 절 |
| ROSpider 사용 설명서 | https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/1_ROSpider_User_Manual.html (2026-09-25) | 서보 24개 세 종류. **상품 페이지와 다른 값**: LiDAR를 LD19(10±0.1 Hz)로, 카메라를 H71°×V46°·30~300 cm로 적었다 |
| 서보 편차 보정 (8.1) | https://docs.hiwonder.com/projects/ROSpider/en/jetson-orin-nano-version/docs/8_Robotic_Arm_Vision_Applications.html (2026-09-25) | 서보 ID 배치 1~24, 중립 500, 그리퍼 중립 개구 2~3 cm |
| HTS-20H 버스 서보 (팔) | https://www.hiwonder.com/products/hts-20h · https://openelab.io/products/hts-20h-bus-servo (2026-09-24) | 무게 58 g, 54.38×20.04×45.50 mm, 9–12.6 V, **20 kg·cm (11.1 V), 0.18 s/60°**, 0~240° |
| Aurora930 Pro 뎁스카메라 | https://wiki.hiwonder.com/projects/Aurora930-Pro/en/latest/index.html | 4장 본문. 해상도는 상품 페이지 이미지로 640×400 확인 (위) |
| STL-19P D500 LiDAR | https://www.hiwonder.com/products/ld19-d300-lidar · https://www.dfrobot.com/product-2610.html (2026-09-25, 검색 요약) | 0.03~12 m, ±45 mm, 6~13 Hz, 5000 Hz. 판매처 요약이라 데이터시트 확인 전 |

## 컨트롤러 (제조사 공식)

| 무엇 | 주소 | 여기서 얻은 값 |
| --- | --- | --- |
| Jetson Orin Nano Super 키트 | https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/ | 67 TOPS, 8GB LPDDR5, 102 GB/s |
| JetPack 6.2 Super Mode | https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules/ | 전력 모드별 성능표 |
| Jetson Nano | https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-nano/product-development/ | 472 GFLOPS, 4GB |
| Raspberry Pi 5 | https://www.raspberrypi.com/products/raspberry-pi-5/ | A76 2.4GHz, 8GB |

**주의**: Orin NX의 GPU 코어 수는 NVIDIA 제품 페이지와 블로그 표기가 엇갈린다 → 미확인.
