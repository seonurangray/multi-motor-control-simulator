# NUCLEO-G431RB 연결표

기준 보드는 MB1367의 NUCLEO-G431RB다. 24 MHz X3 크리스털 기본 연결에서 PLL로 160 MHz를 만든다. UM2505의 X3, PA15, PC0, PC1, PA0, PC4 및 커넥터 연결 상태를 보드의 실제 솔더 브리지와 대조한다. PA0을 ADC로 쓰므로 B1의 PA0 연결은 해제된 상태를 기준으로 한다.

| 신호 | STM32 핀 · 주변장치 | 기준 |
| --- | --- | --- |
| DC PWM / DIR / EN | PA8(TIM1_CH1) / PC4 / PB0 | 10 kHz, DIR=1 정방향, EN=1 허가. PH/EN 호환 드라이버 사용. |
| DC 엔코더 A/B | PC6/PC7(TIM3_CH1/CH2) | 3.3 V 입력, 4체배 카운트 값을 보정값에 입력. |
| Step STEP / DIR / EN | PA15(TIM2_CH1) / PC5 / PB1 | 단발 펄스, DIR 설정 후 5 μs에 상승, 7 μs high. EN=1 허가. 드라이버 극성에 맞는 인터페이스 필요. |
| BLDC PWM A/B/C / EN | PA8/PA9/PA10(TIM1_CH1–3) / PC12 | 외부 3-PWM 인버터 사용. DC PWM과 PA8을 공유하며 모드별 EN이 구동 경로를 선택. |
| ADC1 스캔 | PC0 버스 전압, PC1 DC 전류, PC2/PC3 BLDC 상전류 A/B, PA0 BLDC 각도, PA1 Step 전류 | 입력 0~VDDA 범위. 센서 오프셋과 스케일을 실측해 입력. BLDC는 스위칭 시점과 상관없이 읽을 수 있는 인라인 센싱을 기준으로 사용. |
| FAULT / ARM | PB12(TIM1_BKIN) / PC8 | 둘 다 low 활성. FAULT 연결 분리 시 MCU 내부 풀다운으로 차단. ARM은 외부 누름 스위치, 25 ms 디바운스. |
| CAN RX/TX | PB8/PB9(FDCAN1) | 외부 3.3 V 로직 호환 트랜시버, Classic CAN 500 kbit/s. |
| RS-485 TX/RX/DE | PC10/PC11/PB14(USART3) | 외부 트랜시버, 115200 8N1, DE active high. |

- 전원 보호 입력과 모터 출력은 외부 드라이버와 센서 회로의 저전압 로직을 연결한다. MCU 핀에 모터 전원 또는 차동 버스를 직접 연결할 수 없다. 부팅·리셋 시 모든 EN이 low가 되도록 외부 풀다운이 필요하며, 드라이버 고장·비상 정지 회로는 펌웨어와 별개로 모든 드라이버의 출력을 차단한다.
- ARM은 장비를 연결한 뒤 로컬에서 조작한다. 모드를 바꾸거나 고장을 복구하려면 다시 ARM하고, Step 모드는 안전 위치를 새 원점으로 맞춘다. 호스트는 명령 ID `0x120` (응답 `0x121`) 또는 RS-485 주소 `0x21` 형식으로 유효한 목표를 250 ms 이내에 갱신한다. 기본 설정에서 처음 채택한 통신 링크와 모드가 ARM 세션을 소유한다.
- 보정 헤더에는 각 장비의 전압·전류 한계, ADC 오프셋·스케일, 엔코더 분해능·방향, 각도 범위·전기각 영점, 극쌍 수, Step 펄스 분해능, 제어 게인과 정지 판단 기준을 기록한다. 기존 시뮬레이터와 호스트 테스트의 값은 장비 정격을 결정하는 근거가 아니다.

## 실물 확인 순서

1. 기본 빌드를 ST-LINK로 다운로드하고 부팅과 EN의 low 상태를 확인한다. 부품이 연결되지 않은 기본 빌드는 외부 구동을 허용하지 않는다.
2. 모터 전원을 분리한 상태에서 보정된 ADC 값을 기준 측정과 대조한다. 외부 ARM 및 보호 상태, 각 GPIO 극성, PWM·STEP/DIR 파형, ADC 트리거 시점과 최악 제어 실행 시간을 확인한다.
3. 전류 제한 전원을 사용해 DC를 먼저 확인한다. 저속에서 호스트 명령, 정지, 고장 입력과 타임아웃을 점검한다. Step은 수동 원점과 위치 오차, BLDC는 전기각·상 순서·전류 방향 및 모터별 게인을 확인한다.
4. 외부 CAN·RS-485에서 정상·오류 프레임과 응답을 확인하고, 각 시험의 부품·전원 조건·파형·관찰값을 기록한다.

[ST MB1367 사용자 매뉴얼](https://www.st.com/resource/en/user_manual/dm00556337-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf) · [STM32G431RB 데이터시트](https://www.st.com/resource/en/datasheet/stm32g431rb.pdf) · [STM32G431 에라타](https://www.st.com/resource/en/errata_sheet/es0431-stm32g431xx441xx-device-errata-stmicroelectronics.pdf)
