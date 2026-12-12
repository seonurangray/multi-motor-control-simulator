# NUCLEO-G431RB용 모터 제어 펌웨어

프로젝트관리 보고서의 제어 유닛을 STM32G431RB용 펌웨어로 구현했다. DC 속도 PID, Step 위치 명령, BLDC FOC, Classic CAN·RS-485와 보호 처리를 C++17로 구성했다. STM32CubeG4 HAL로 실제 MCU 주변장치를 설정하고, FreeRTOS의 통신 태스크와 TIM1에 동기화된 ADC/DMA 제어 루프를 사용한다.

## Windows에서 재현

Git, PowerShell과 Windows용 Arm GNU Toolchain이 필요하다. 이번 빌드는 GNU Arm Embedded 7.2.1 (7-2017-q4-major), STM32CubeG4 v1.6.2 (`1d9f035`)와 그 태그에 고정된 FreeRTOS를 사용했다. 이 스크립트는 GCC 11 이전 링커에 맞춰 ST 링커 스크립트의 선택적 `READONLY` 표기만 빌드 폴더에 복사하며 제거한다.

```powershell
git clone --depth 1 --branch v1.6.2 https://github.com/STMicroelectronics/STM32CubeG4.git C:\dev\STM32CubeG4
git -C C:\dev\STM32CubeG4 submodule update --init --depth 1 `
  Drivers/CMSIS/Device/ST/STM32G4xx Drivers/STM32G4xx_HAL_Driver `
  Middlewares/Third_Party/FreeRTOS

.\firmware\build.ps1 -CubeG4 C:\dev\STM32CubeG4 -Toolchain C:\dev\arm-toolchain\bin
.\firmware\test-windows.cmd C:\path\to\python.exe
```

펌웨어 스크립트는 `build/stm32`에 `motor-control-g431rb.elf`, `.hex`, `.map`을 생성한다. Windows 호스트 테스트에는 Visual Studio의 C++ 빌드 도구와 Python 3이 필요하다. Linux/macOS에서는 기존 `make test`로 PC 테스트와 펌웨어 제어 로직을 함께 확인할 수 있다. 보드 설정은 [io.cpp](board/io.cpp)와 [communication.cpp](board/communication.cpp)에서 직접 관리한다. 빌드에는 ST의 시작 코드와 링커 설정을 사용한다.

## 제어 · 보호 동작

- TIM1은 10 kHz PWM을 생성하고 CH4로 ADC 스캔을 시작한다. ADC는 전압과 5개 센서 채널을 DMA에 전달한다. 속도 루프는 1 kHz, BLDC 전류 루프는 10 kHz 목표로 설정했다. 제어 실행 시간과 스위칭 대비 샘플 위치는 벤치에서 측정한다.
- DC는 TIM3 엔코더와 외부 드라이버의 PWM·DIR을 사용한다. 매 샘플에서 듀티를 90% 이내로 제한하고, 방향이 바뀔 때 구동을 잠시 끈다. 구동 명령이 지속되는데 엔코더가 움직이지 않으면 고장으로 잠근다.
- Step은 가감속 프로파일을 따라 TIM2 단발 펄스를 출력한다. 펄스의 명령 위치는 재설정 후 수동으로 잡은 원점을 기준으로 하며, 탈조와 실제 위치는 별도 센서로 측정한다.
- BLDC는 각도와 2상 인라인 전류를 사용한다. 세 번째 상 전류를 계산한 뒤 Clarke·Park 변환, d·q축 전류 PI, 역변환을 거쳐 3상 PWM에 반영한다. 외부 인버터는 3-PWM 입력의 상보 게이트와 데드타임을 제공해야 한다.
- 부팅 시 외부 구동 허가를 끈다. ADC 누락, 잘못된 센서값, 드라이버 고장, 전압·전류 한계 초과, 명령 만료가 발생하면 출력을 끄고, 로컬 스위치 조작과 같은 모드의 새 목표 명령을 거쳐 다시 시작한다. TIM1 BKIN은 PWM을 하드웨어에서 차단하며 IRQ에서 STEP과 외부 EN을 끈다. 독립적인 하드웨어 고장 차단 신호도 드라이버의 출력 차단 입력에 연결해야 한다.

## 벤치 연결

기본 빌드의 구동 허가는 잠겨 있다. 플랫폼에 맞는 드라이버, 센서와 실제 모터를 확보한 뒤 [보드 연결표](board/BOARD.md)를 사용한다. 실측 보정 헤더는 [양식](board/commissioning.example.hpp)을 바탕으로 작성하고 `-CommissioningHeader C:\path\to\commissioning.hpp`로 전달한다. 보고서에 사용한 수치는 [호스트 테스트](../tests/firmware_test.cpp)의 입력값과 산출값이다.
