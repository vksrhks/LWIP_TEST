# 📝 MC Protocol 3E 통신 구현 스텝바이 스텝(Step-by-Step) 계획서

> **⚠️ 작업 원칙**
> 이 기능은 한 번에 모든 코드를 작성하지 않습니다. AI는 아래 표기된 **Step 1**부터 순차적으로 사용자에게 어떤 코드를 작성/수정할지 제안한 뒤 대기합니다.
> 오직 사용자가 **"코드 확인 진행해줘"** 라고 명확한 승인을 던질 때만, 해당 Step 1개의 실제 코드 작성을 수행하고 다음 Step 제안으로 넘어갑니다. (새로운 채팅창에서도 이 문서를 읽어 진행 상황을 동기화합니다.)

---

## 🟩 [Step 1] LwIP 및 Ethernet 기초 환경 활성화 (CubeIDE)
*   **상태**: 대기중 (승인 시 바로 가이드 안내)
*   **작업 내용**: 
    1. **CubeMX(.ioc) 수정은 AI가 직접 건드리지 않고, 전적으로 사용자가 직접 수행**합니다.
    2. AI는 사용자가 CubeIDE 화면에서 ETH 핀 활성화 및 LwIP(OS 모드) 미들웨어를 쉽게 켜고 고정 IP를 세팅할 수 있도록 **체크리스트 형태의 가이드**만 제공합니다.
    3. 사용자가 IOC 설정을 마치고 프로젝트 코드를 Generate(생성)했다고 알려주면 다음 스텝으로 넘어갑니다.
## ⬜ [Step 2] 프로토콜 상수 및 패킷 구조체 정의 (`mc_protocol.h`)
*   **상태**: 대기중
*   **작업 내용**:
    1. `Appli/Core/Inc/mc_protocol.h` 파일을 신규 생성.
    2. 과거 `tcpClient.c`의 하드코딩 배열을 대체할 `#pragma pack(1)` 기반의 명시적 3E 프레임 헤더(Request Header, Response Header) 구조체 정의.
    3. `0x0401` (Read), `0x1401` (Write) 등의 커맨드 매크로 상수화.

## ⬜ [Step 3] 통신 태스크 뼈대 및 연결 로직 작성 (`mc_protocol.c` Base)
*   **상태**: 대기중
*   **작업 내용**:
    1. `Appli/Core/Src/mc_protocol.c` 파일을 신규 생성.
    2. FreeRTOS 위에서 구동될 `MC_Client_Task` 스레드 껍데기 작성.
    3. `netconn_new`, `netconn_connect` 등을 사용해 타겟 PLC 서버 IP로 지속적으로 연동(Auto-reconnect)되는 LwIP 소켓 파이프 개통.
    4. **[핵심 아키텍처: Ping-Pong 동기화 및 CPU 보호]** 무작정 1ms마다 데이터를 쏘는 것이 아니라, 과거 `tcpClient.c`의 안전장치(State Machine) 철학을 계승합니다. 루프 내에서 `netconn_write`로 전송 후, `netconn_recv`에 진입하여 **PLC의 응답 데이터가 도착할 때까지 통신 태스크를 강제 Sleep(Block) 시키는 핑퐁 방식**으로 작성합니다. 이를 통해 메인 아날로그 루프의 CPU 할당량을 100% 보장합니다.

## ⬜ [Step 4] 동적 프레임 패킹 및 전송 로직 구현 (Write Stream)
*   **상태**: 대기중
*   **작업 내용**:
    1. 외부에서 호출할 래퍼 함수 `MC_Read_D_Register(addr, count)` 및 `MC_Write_D_Register(...)` 구현.
    2. 함수 호출 시 **Step 2**에서 만든 구조체에 파라미터를 담아 바이트 스트림(Little Endian 변환 적용)으로 Pack한 뒤 `netconn_write` 로 전송하는 제너레이터(Generator) 구현. 

## ⬜ [Step 5] 수신 콜백(Recv) 판별 및 시스템 전역 변수 매핑 로직
*   **상태**: 대기중
*   **작업 내용**:
    1. PLC로부터 `0xD0 0x00 ...` 응답이 올 때 `netconn_recv`로 낚아채어 패킷 디코딩.
    2. 읽어온 값을 시스템 데이터 (OSREGISTER 역할을 할 전역 변수 구조체) 에 복사하여 저장하는 데이터 동기화 구현.

---
> **[AI 주의 사항]** 현재 사용자의 코멘트는 **Step 1** 준비 단계입니다. 사용자가 **"코드 확인 진행해줘"** 라고 지시하면 비로소 Step 1의 IOC 셋업을 시작하십시오.
