# STM32F103 Practice (2026.12.14)
**NUCLEO-F103RB 로 하는 STM32 연습 — 레지스터 직접 제어부터 FreeRTOS 까지**

> ESP32 에서 쓰던 모터 제어 펌웨어를 STM32H755 로 옮기기 전에, 필요한 기능(상보 PWM · 데드타임 · PWM 동기 ADC · 하드웨어 차단 · RTOS 일 나누기)을
> 싼 F103 보드로 하나씩 먼저 해 본 연습 모음입니다.
>
> 본 프로젝트: [MotorDriver-Firmware-STM32H755](https://github.com/YouYCJS/Personal-MotorDriver-Firmware-STM32H755) (비공개)

## 개요
- **보드**: NUCLEO-F103RB (STM32F103RB, Cortex-M3)
- **방식**: 대부분 HAL 없이 **레지스터를 직접** 다룸 → 타이머 · ADC 가 실제로 어떻게 움직이는지 익히기
- **빌드**: STM32CubeIDE 에 들어 있는 `arm-none-eabi-gcc` 를 `build.bat` 으로 바로 부름 (IDE 안 열어도 됨)
- **확인**: ST-LINK 가상 COM 으로 printf 를 보고, 키보드 명령으로 arm / 듀티 / 차단을 시험

## 연습 목록

| # | 폴더 | 배운 것 |
|---|---|---|
| 0 | `F103_HAL_First` | CubeIDE · HAL 로 만든 첫 프로젝트(뼈대) |
| 1 | `F103_LED_printf` | LED 깜빡이기 + USART2 printf (가상 COM), 버튼 입력. 레지스터 직접 |
| 2 | `F103_PWM_ADC` | 64MHz 클럭(PLL), **TIM1 상보 PWM 20kHz + 데드타임 500ns**, ADC(전압 · VDD · 칩 온도), arm 전 출력 꺼짐 |
| 3 | `F103_ADC_SYNC` | **PWM 주기에 맞춘 ADC**(모터 전류 재는 방식): TIM1 TRGO → 주입 그룹, 느린 값은 DMA 순환 |
| 4 | `F103_BKIN` | **TIM1 BKIN 하드웨어 차단**: 핀이 LOW 면 CPU 와 상관없이 출력 즉시 꺼짐, 수동 재-arm |
| 5 | `F103_RTOS` | **FreeRTOS 로 일 나누기**: 20kHz 제어 인터럽트 + 감시 · 명령 · 상태 · LED 작업, 제어가 멈추면 소프트웨어 차단 |

## 결과 (요약)
- **BKIN 차단**: 핀 LOW → 출력 꺼짐까지 약 0.5~0.6µs. 차단 중 arm 거절, 풀려도 저절로 안 켜짐
- **FreeRTOS**: 제어 인터럽트 20,000회/초, 1회 1.7µs(CPU 3.3%). ADC 트리거를 끊으면 감시 작업이 3ms 뒤 출력 차단
- **실수에서 배운 것**: 시험용 핀을 일반 출력으로 두어 PWM 핀과 맞선 일이 있어 → 열린 드레인으로 바꿈

## 빌드 · 굽기
각 폴더에서:
```
build.bat          :: 빌드
build.bat flash    :: 빌드 + 보드에 굽기 (ST-LINK)
```
`build.bat` 안의 `GCC` · `CLI` 경로는 STM32CubeIDE 2.3.0 기본 설치 위치 기준입니다. 다른 버전이면 경로를 고칩니다.

## 연결 (연습 4 · 5)
- 시험용 선: **A0(PA0) ↔ PB12** — PA0 를 열린 드레인으로 LOW 로 내려 BKIN(PB12) 차단을 걸어 봄
- PWM 출력: PA8(D7) = CH1, PB13 = CH1N

## 회고
- HAL 대신 레지스터로 짜 보니 타이머 · ADC 트리거 · 차단 동작을 정확히 이해하게 됨
- 본 펌웨어(H755)에서 쓸 안전 구조(arm 전 꺼짐 · 하드웨어 차단 · 감시 작업)를 미리 검증
