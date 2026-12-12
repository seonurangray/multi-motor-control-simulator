# 아키텍처와 실행 모델

이 문서는 C++17 시뮬레이션 엔진과 Python 로컬 서버, 브라우저 화면 사이의 경계를 설명합니다. 브라우저 실행과 명령줄 실행은 같은 바이너리와 결과 형식을 사용합니다.

## 실행 흐름

```mermaid
flowchart LR
    Browser["브라우저"] -->|"POST /api/run"| HTTP["로컬 Python 서버"]
    HTTP -->|"CLI 인자"| Engine["C++ 시뮬레이션 루프"]
    CLI["명령줄"] --> Engine
    Engine --> Frames["가상 CAN / RS-485"]
    Frames -->|"해석된 목표값"| Engine
    Engine -->|"목표 · 이전 상태"| Motor["제어기와 모터 모델"]
    Motor -->|"전류 · 속도 · 위치"| Engine
    Engine -->|"전압 · 전류"| Power["전원 보호"]
    Power -->|"출력 허용 또는 차단"| Engine
    Engine -->|"샘플 · 이벤트 · 요약 JSON"| HTTP
    HTTP --> Browser
```

| 모듈 | 하는 일 |
| --- | --- |
| [모터](src/motors.hpp) | 각 모드의 `command()`가 전압 명령을 계산하고 `advance()`가 인가된 전압으로 모델 상태를 갱신합니다. |
| [전원 보호](src/power.hpp) | 버스 전압과 보호 입력 전류를 확인하고, 고장 상태를 기록해 명시적으로 리셋할 때까지 출력 차단 상태를 유지합니다. |
| [가상 통신](src/transport.cpp) | 목표 명령과 수락 응답의 페이로드를 생성·해석하고 길이, 식별자, 지원 모드, 체크섬을 검사합니다. |
| [실행 루프](src/simulation.cpp) | 목표 적용·보호 판단·모델 적분·데이터 수집 순서를 관리합니다. |
| [로컬 서버](web/server.py) | 요청 형식과 범위를 검사하고 CLI를 호출한 뒤 결과 JSON을 반환합니다. 기본 바인딩은 `127.0.0.1`입니다. |
| [브라우저 UI](web/static/app.js) | 엔진의 샘플을 표시하고, 마지막 실행 결과를 CSV로 저장합니다. |

## 시간 간격과 보호 순서

| 항목 | 설정 |
| --- | --- |
| 모터 상태 적분 · BLDC 전류 제어 | 0.1 ms |
| DC·BLDC 속도 제어 · Step 위치 명령 갱신 | 1 ms |
| 시간별 결과 샘플링 | 10 ms, 실행 종료 시각 포함 |
| 목표 명령 적용 | 실행 시작 0.25초 |
| 고장 시나리오 | 총 실행 시간의 65% 시점부터 0.10초 동안 입력 주입 |
| 선택적 리셋 | 고장 주입 시작 0.18초 뒤 한 번 시도 |

각 적분 단계에서 보호 모듈을 먼저 확인하고, 구동 가능 상태일 때만 모터 제어기가 계산한 전압을 적용합니다. 출력 차단 후에도 모델 상태는 계속 적분되므로 잔류 전류와 감속을 관찰할 수 있습니다. 그래프의 **보호 입력 전류**는 고장 주입 값을 포함하고, **최대 상전류**는 모터 모델의 계산값을 사용합니다.

## 제어 모델

- **DC**는 전기자 전류와 회전자 속도·각도를 적분합니다. 속도 PID는 측정값의 변화율과 출력 전압 한계를 반영합니다. [University of Michigan DC Motor Speed 모델](https://ctms.engin.umich.edu/CTMS/?example=MotorSpeed&section=SimulinkModeling)
- **Step**은 목표 각도를 1/16 마이크로스텝으로 양자화하고 속도·가속도 제한에 따라 위치 명령을 생성합니다. 두 상의 사인·코사인 전류 목표로부터 구동 전압을 계산합니다. [Texas Instruments MSPM0 Motor Control](https://www.ti.com/lit/an/sprad34b/sprad34b.pdf)
- **BLDC**는 회전자 각도를 입력으로 사용하는 정현파 3상 영구자석 모터 모델입니다. Clarke·Park 변환과 d·q 전류 PI를 사용하고, 역변환한 평균 상전압을 모델에 전달합니다. [Microchip 센서 기반 FOC 애플리케이션 노트](https://www.microchip.com/content/dam/mchp/documents/OTH/ApplicationNotes/ApplicationNotes/Sensored-Encoder-Based%29-Field-Oriented-Control-of-Three-Phase-Permanent-Magnet-Synchronous-DS00002757A.pdf)

## 가상 프레임 형식

공통 페이로드는 8바이트입니다. 버전·명령·모터·순번이 각각 1바이트이고, 마지막 4바이트는 목표값에 1,000을 곱한 부호 있는 리틀엔디언 정수입니다.

| 방식 | 프레임 |
| --- | --- |
| CAN | 목표 명령 ID `0x120`, 수락 응답 ID `0x121`, 공통 8바이트 페이로드 |
| RS-485 | 시작 바이트 `0xA5`, 주소 `0x21`, 길이, 공통 페이로드, CRC-16/CCITT-FALSE |

RS-485 프레임의 CRC는 주소부터 페이로드 끝까지 계산해 상위 바이트부터 저장합니다. 두 방식은 동일한 제어 명령을 모델링하며, 통신 지연과 물리 매체는 모델 범위에 포함되지 않습니다.

## 입력과 결과

`POST /api/run`은 JSON 설정을 받습니다. `motor`는 `dc`, `stepper`, `bldc`를 사용하며, `target`의 단위는 DC·BLDC에서 rpm, Step에서 도(°)입니다. `transport`는 `can` 또는 `rs485`, `scenario`는 `normal`, `overcurrent`, `overvoltage` 중 하나입니다. `duration_s`는 1–15초이고 `reset`은 고장 시나리오의 선택적 복구 명령입니다.

| 결과 필드 | 내용 |
| --- | --- |
| `config` | 실행 모드, 목표와 단위, 실행 시간, 통신 방식 및 보호 시나리오 |
| `summary` | 최종 속도·위치, 최대 모델 상전류, 차단 상태, BLDC 전압 제한 동작 여부 |
| `events` | 명령, 수락 응답, 고장, 리셋의 시각과 프레임 |
| `samples` | 시간, 목표값, 속도·위치, 버스·구동 전압, 전류, 구동 상태 |

## 검증 경계

`make test`는 PID 출력 제한, 좌표 변환 왕복, 프레임 오류 처리, 보호 상태 전이, 세 모터의 정상 응답, CLI 입력 검증, 로컬 HTTP 호출을 검사합니다. 제어 상수와 정격은 소프트웨어 모델에 적용되는 값이며, 하드웨어 연결 없이 동일한 초기 상태와 설정으로 결과를 재현합니다.

## STM32 제어 유닛

[펌웨어 제어 루프](firmware/control_loop.cpp)는 샘플에 포함된 전압, 전류, 속도, 각도를 사용한다. 모델의 시간 적분은 PC 시뮬레이터에 있고, PID·좌표변환·가감속·프레임·전력 한계 판단은 MCU에서도 같은 컴포넌트를 호출한다.

STM32G431RB는 TIM1에 맞춰 센서를 샘플링하며, FreeRTOS 태스크가 CAN·RS-485 수신 명령을 전달한다. 실제 ADC·GPIO·PWM·STEP의 핀 배치와 벤치 확인 순서는 [보드 연결표](firmware/board/BOARD.md)에 기록했다. Windows ARM 빌드와 호스트 입력 시험 결과를 재현하는 방법은 [펌웨어 빌드 안내](firmware/README.md)에 있다.
