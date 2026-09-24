---
id: ref-product-pages
title: 상품·부품 페이지
type: reference
status: active
updated: 2026-09-24
tags: [price, spec, source]
related: [index-sources, doc-kit-comparison, doc-controller-comparison, doc-hardware, doc-facts, ref-hexapod-research]
---

# 상품·부품 페이지

**가격과 사양의 출처.** 조회일을 반드시 같이 적는다.

## 로봇

| 무엇 | 주소 | 조회일 | 여기서 얻은 값 |
| --- | --- | --- | --- |
| ROSpider 상품 | https://www.hiwonder.com/products/rospider | 2026-09-19 | 등급 4종 가격, 컨트롤러 추가금, 변형 24개 |
| 같은 페이지 사양표 | 위와 같음 | 2026-09-22 | "Product weight 3.2 KG (Ultimate Kit)", 18×35KG 버스 서보 |
| 상품 데이터(JSON) | `/products/rospider.js` | 2026-09-19 | 변형별 가격. 등급가 + 컨트롤러 추가금의 단순 합 |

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
| HTS-20H 버스 서보 (팔) | https://www.hiwonder.com/products/hts-20h · https://openelab.io/products/hts-20h-bus-servo (2026-09-24) | 무게 58 g, 54.38×20.04×45.50 mm, 9–12.6 V, **20 kg·cm (11.1 V), 0.18 s/60°**, 0~240° |
| Aurora930 Pro 뎁스카메라 | https://wiki.hiwonder.com/projects/Aurora930-Pro/en/latest/index.html | 4장 본문. 해상도는 **미확인** |

## 컨트롤러 (제조사 공식)

| 무엇 | 주소 | 여기서 얻은 값 |
| --- | --- | --- |
| Jetson Orin Nano Super 키트 | https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/ | 67 TOPS, 8GB LPDDR5, 102 GB/s |
| JetPack 6.2 Super Mode | https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules/ | 전력 모드별 성능표 |
| Jetson Nano | https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-nano/product-development/ | 472 GFLOPS, 4GB |
| Raspberry Pi 5 | https://www.raspberrypi.com/products/raspberry-pi-5/ | A76 2.4GHz, 8GB |

**주의**: Orin NX의 GPU 코어 수는 NVIDIA 제품 페이지와 블로그 표기가 엇갈린다 → 미확인.
