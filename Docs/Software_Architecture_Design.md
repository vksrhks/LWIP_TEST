# 💻 FADv4.0 소프트웨어/시스템 구조 명세 (Software Architecture)

---

## 1. 🌐 상위 제어망 연동: MC 프로토콜 (MELSEC Communication Protocol)
> **담당:** Control Board (H7S78) 집중 통제

*   **통신 매체**: 이더넷 (TCP/IP) 의존 가상 `3E 프레임 (바이너리 모드)`
*   **제어 역할**: MCU가 **서버(Server)** 역할을 수행하며 PLC가 클라이언트.
*   **데이터 맵 구성**: EHD 및 Sub Con 센서 데이터(Read)와 제어 지령치(Write)를 `D 레지스터` 가상 주소에 구조체 패킹으로 묶어 Batch 송수신 처리. (`0x0401` / `0x1401`)
*   **제어 포인트**: LwIP 이더넷 처리를 RTOS 비동기 큐에 배정하여 ADC 샘플링 루틴과 분리. 엔디안 변환기(Dynamic Packet Generator) 구축.

---

## 2. 🔄 외부 센서 보드 고속 데이터 수신망 (External SPI Comm.)
> **설계 목표:** 시스템 상 외부에 단독으로 존재하는 엔코더 취합 보드 등으로부터 8CH ENC 등 변동 데이터를 H7S78 메인 보드로 실시간 수신.

*   **통신 버스**: `SPI (3.3V logic)` 메인 데이터 수신망 및 알람용 `GPIO (TRI)` 인터럽트 지정.
*   **수신 아키텍처**: H7S78은 SPI Slave (또는 파서) 역할을 수행하며, 외부 데이터를 DMA 더블 버퍼링으로 주기적/비동기적 취득하여 CPU 부하를 제거.

---

## 3. 📊 시스템 주변장치 제어 태스크 (Peripherals)
> **담당:** Control Board (H7S78)

*   **UI 디스플레이 (LCD Touch)**: STM32H7S78-DK (디스커버리 킷) 본연의 내장 LCD와 **TouchGFX 4.25 (버전 통일 필수)** 프레임워크 전면 활용.
    *   **🚨 MPU 레벨의 D-Cache 동기화 보호**: 외부 SDRAM 프레임버퍼 렌더링 시 가로줄(Tearing)을 막기 위해 템플릿의 `MPU_Config()` 캐시 우회(Write-Through/Non-cacheable) 코드를 임의 개조/주석처리 금지.
*   **데이터 로깅 (FatFS SD Card)**: 시스템 알람, 주요 지령 변경 이력(LOG) 누적 저장 태스크.
*   **절연 제어 태스크**: 옵토커플러를 거친 프로그래밍 릴레이 트리거 및 Sub Con 디지털 모션(On/Off) 제어.
*   **정밀 아날로그 루프**: 고속 SPI `DAC80004` 제어를 통한 4CH 16비트 출력 갱신, DMA 기반 16비트 ADC 수집 및 소프트웨어 필터링(Moving Average 등) 구현.

---

## 4. 펌웨어 무선 업데이트 체계 (TFTP 기반 IAP)
> **설계 목표:** 장비 개방이나 JTAG(ST-Link) 연결 없이 랜선(Ethernet)을 통해 원격으로 펌웨어를 덮어씌우는 In-Application Programming 메커니즘 구축.

*   **통신 스펙**: `LwIP UDP 포트 69번` 기반의 **TFTP Server** 구동.
*   **메모리 맵 (H7S 내부 64KB 한계 정면돌파)**:
    *   `[Boot 영역 펌웨어]`: 단 64KB밖에 없는 내부 플래시 제약을 뚫기 위해, LwIP와 TFTP 서버 코드만 극한으로 다이어트(`-Os` 최적화 옵션)하여 배치. 수신된 펌웨어 바이너리를 외부 플래시 메모리에 기록함. (RTOS나 GUI 코드 절대 진입 불가)
    *   `[Appli 영역 펌웨어]`: 실제 구동할 거대한 코어 로직(본 명세서의 1~3번 기능 전체)은 외부 메모리에서 XIP(eXecute-In-Place)로 실행.
*   **점프(Jump) 제어**: Boot 영역이 다운로드 및 기록을 완료하면 Appli 플래시 영역으로 점프하며, 메인 펌웨어는 실행 직후 반드시 인터럽트 벡터 오프셋(`SCB->VTOR`)을 자신의 외부 메모리 시작 주소로 재할당(Relocation)해야 충돌을 방지함.
