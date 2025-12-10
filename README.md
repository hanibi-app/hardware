# 한니비 (Hannibi) - 미생물 음식물 처리기 하드웨어

<div align="center">

<img src="project-images/logo.png" alt="한니비 로고" width="200" />

**미생물을 활용한 친환경 음식물 처리 시스템**

[![Arduino](https://img.shields.io/badge/Arduino-Mega%20%7C%20Nano-00979D?style=flat&logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Status](https://img.shields.io/badge/status-active-success.svg)]()

</div>

---

## 📋 목차

- [개요](#개요)
- [주요 기능](#주요-기능)
- [하드웨어 구성](#하드웨어-구성)
- [시스템 아키텍처](#시스템-아키텍처)
- [빠른 시작](#빠른-시작)
- [사용법](#사용법)
- [설정](#설정)
- [네트워크 진단](#네트워크-진단)
- [개발 환경](#개발-환경)
- [프로젝트 구조](#프로젝트-구조)
- [문제 해결](#문제-해결)

---

## 🎯 개요

**한니비(Hannibi)**는 미생물을 활용하여 음식물 쓰레기를 효율적으로 처리하는 IoT 기반 하드웨어 시스템입니다.**

- ✅ **자동화된 처리 과정**: 음식물 투입부터 완료까지 자동 제어
- ✅ **실시간 모니터링**: 온도, 습도, 무게, 가스 농도 실시간 측정
- ✅ **스마트 네트워크**: 백엔드 서버와 연동하여 원격 모니터링 및 제어
- ✅ **안전한 운영**: 자율 제어 모드로 네트워크 장애 시에도 안정적 운영

---

## ✨ 주요 기능

### 🔄 자동 처리 프로세스
- **IDLE** → **INPUT** → **MEASURING** → **MIXING** 상태 자동 전환
- 음식물 투입 시 자동 무게 측정 및 처리 시작
- 모터 사이클: 60초 ON / 60초 OFF 자동 반복

### 🌡️ 온도 제어
- 목표 온도: **80°C**
- 재가열 임계값: **70°C**
- 히터/팬 자동 제어로 최적 온도 유지

### 📊 센서 모니터링
- **무게 측정**: HX711 로드셀 (정밀도 ±2g)
- **온도/습도**: SHT20 센서
- **가스 농도**: SGP40 VOC 센서
- 실시간 데이터 수집 및 백엔드 전송

### 🌐 네트워크 기능
- ENC28J60 이더넷 모듈
- DHCP 자동 IP 할당 (실패 시 정적 IP)
- 백엔드 API 서버 연동
- 네트워크 진단 및 상태 모니터링

### 🖥️ 사용자 인터페이스
- Nextion 터치스크린 디스플레이
- 직관적인 버튼 제어
- 실시간 상태 표시

---

## 🔧 하드웨어 구성

### 메인 컨트롤러 (Arduino Mega)
- **디스플레이**: Nextion 터치스크린 (Serial2, 9600 baud)
- **네트워크**: ENC28J60 이더넷 모듈
- **무게 센서**: HX711 로드셀 (DOUT: Pin 8, SCK: Pin 9)
- **환경 센서**: 
  - SHT20 온도/습도 센서 (I2C, 0x40)
  - SGP40 VOC 센서 (I2C, 0x59)
- **서보 모터**: 뚜껑 제어 (Pin 45)
- **부저**: 시스템 알림 (Pin A10)
- **통신**: RS485 (Nano 보드와 통신)

### 자율 제어 보드 (Arduino Nano)
- **릴레이 제어**:
  - 모터 (Pin 7)
  - 히터 (Pin 6)
  - 패드 히터 (Pin 5)
  - 팬 (Pin 4)
  - UV 램프 (Pin 8)
- **온도 센서**: NTC 서미스터 (A0, A1)
- **통신**: RS485 (Mega와 통신, 57600 baud)

### 시스템 구조도

```
┌─────────────────────────────────────────┐
│         Arduino Mega (메인)             │
│  ┌──────────┐  ┌──────────┐  ┌──────┐  │
│  │ Nextion  │  │ ENC28J60 │  │ HX711│  │
│  │ Display  │  │ Ethernet │  │Scale │  │
│  └──────────┘  └──────────┘  └──────┘  │
│  ┌──────────┐  ┌──────────┐            │
│  │ SHT20    │  │ SGP40    │            │
│  │ Temp/Hum │  │ VOC      │            │
│  └──────────┘  └──────────┘            │
│         │                               │
│    RS485│                               │
│         ▼                               │
│  ┌──────────────────────────────┐      │
│  │  Arduino Nano (자율 제어)     │      │
│  │  ┌──────┐  ┌──────┐  ┌─────┐ │      │
│  │  │Motor │  │Heater│  │ Fan │ │      │
│  │  │Relay │  │Relay │  │Relay│ │      │
│  │  └──────┘  └──────┘  └─────┘ │      │
│  │  ┌──────┐  ┌──────┐          │      │
│  │  │Pad   │  │ UV   │          │      │
│  │  │Heater│  │ Lamp │          │      │
│  │  └──────┘  └──────┘          │      │
│  └──────────────────────────────┘      │
└─────────────────────────────────────────┘
```

---

## 🏗️ 시스템 아키텍처

### 프로세스 상태 머신

```
┌─────────┐
│  IDLE   │ ◄─── 처리 완료 또는 중지
└────┬────┘
     │ 뚜껑 열림 감지
     ▼
┌─────────┐
│  INPUT  │ ◄─── 음식물 투입 대기
└────┬────┘
     │ 뚜껑 닫힘 감지
     ▼
┌─────────┐
│MEASURING│ ◄─── 무게 안정화 대기 (최대 5분)
└────┬────┘
     │ 무게 안정화 또는 시작 버튼
     ▼
┌─────────┐
│  MIXING │ ◄─── 모터 사이클 실행 중
└────┬────┘
     │ 처리 완료
     └───► IDLE
```

### 통신 프로토콜

- **Mega ↔ Nano**: RS485 (57600 baud)
  - `CMD_START`: 모터 시작 (duration 포함)
  - `CMD_STOP`: 모터 중지
  - `CMD_TIME_SYNC`: 시간 동기화
  - `CMD_ADD_TIME`: 처리 시간 추가
  - `FRAME_STATUS`: Nano 상태 보고 (1초마다)

- **Mega ↔ Backend**: HTTP/JSON
  - 센서 데이터 전송 (주기적)
  - 이벤트 전송 (FOOD_INPUT, PROCESSING_COMPLETED 등)
  - 설정 수신 (처리 간격 등)

---

## 🚀 빠른 시작

### 1. 필수 요구사항

- Arduino IDE 1.8.x 이상
- Arduino Mega 2560
- Arduino Nano
- 필요한 라이브러리:
  - `HX711-master` (로드셀)
  - `UIPEthernet` (이더넷)
  - `Servo` (서보 모터)

### 2. 설정 파일 구성

`config.h` 파일을 열어 네트워크 설정을 확인하세요:

```cpp
// Device ID
#define DEVICE_ID "ETCOM-001"

// MAC Address (ENC28J60)
#define MAC_ADDRESS { 0x02, 0x11, 0xA5, 0x7C, 0xB2, 0x36 }

// Static IP (DHCP 실패 시 사용)
#define STATIC_IP_ADDR      192, 168, 0, 200
#define STATIC_GATEWAY_ADDR 192, 168, 0, 1

// Backend API Server
#define BACKEND_API_IP   43, 200, 77, 84
#define BACKEND_API_PORT 3000
```

### 3. 업로드 순서

1. **Arduino Nano 업로드**
   ```bash
   # nano/nano.ino 파일을 Nano 보드에 업로드
   ```

2. **Arduino Mega 업로드**
   ```bash
   # main/main.ino 파일을 Mega 보드에 업로드
   ```

### 4. 초기 설정

1. 전원 연결 후 부팅 대기
2. 네트워크 연결 확인 (자동 DHCP 또는 정적 IP)
3. 컨테이너 오프셋 설정 (버튼 b4 누름)

---

## 📖 사용법

### 기본 사용 흐름

#### 1️⃣ 음식물 투입
1. 터치스크린에서 **"START"** 버튼 또는 물리 버튼 **b1** 누름
2. 뚜껑이 자동으로 열림
3. 음식물을 투입

#### 2️⃣ 무게 측정
1. 뚜껑을 닫음 (자동 감지)
2. 시스템이 무게 안정화 대기 (최대 5분)
3. 무게가 안정되면 자동으로 처리 시작

#### 3️⃣ 처리 진행
- 모터가 **60초 ON / 60초 OFF** 사이클로 작동
- 온도가 **80°C** 목표로 자동 제어
- 처리 상태가 터치스크린에 실시간 표시

#### 4️⃣ 처리 완료
- 설정된 시간이 지나면 자동 완료
- 완료 알림음 발생
- 상태가 **IDLE**로 전환

### 터치스크린 버튼

| 버튼 | 기능 | 설명 |
|------|------|------|
| **b1** | 시작/뚜껑 닫기 | 음식물 투입 시작 또는 뚜껑 닫기 |
| **b2** | 중지 | 처리 중지 (IDLE 상태로 전환) |
| **b3** | 일시정지/재개 | 모터 일시정지 또는 재개 |
| **b4** | 컨테이너 오프셋 저장 | 현재 무게를 컨테이너 무게로 저장 |
| **b5** | 네트워크 진단 | 네트워크 연결 상태 진단 |

### 시리얼 모니터 명령어

시리얼 포트(115200 baud)에서 사용 가능한 명령어:

| 명령 | 기능 |
|------|------|
| `t` | 로드셀 영점 조정 (Tare) |
| `c` | 로드셀 캘리브레이션 |
| `r` | 로드셀 원시값 표시 |
| `w` | 현재 무게 읽기 |
| `m` | 테스트 모드 토글 |

---

## ⚙️ 설정

### 네트워크 설정

#### DHCP 모드 (기본)
- 자동으로 IP 주소 할당
- DHCP 실패 시 정적 IP로 자동 전환

#### 정적 IP 모드
`config.h`에서 정적 IP 설정:
```cpp
#define STATIC_IP_ADDR      192, 168, 0, 200
#define STATIC_GATEWAY_ADDR 192, 168, 0, 1
#define STATIC_MASK_ADDR    255, 255, 255, 0
#define STATIC_DNS_ADDR     8, 8, 8, 8
```

### 온도 제어 설정

`nano/nano.ino`에서 온도 설정:
```cpp
constexpr int16_t TEMP_TARGET = 80;      // 목표 온도 (℃)
constexpr int16_t TEMP_REHEAT = 70;      // 재가열 임계값 (℃)
constexpr int16_t TEMP_HYSTERESIS = 2;   // 히스테리시스 (±℃)
```

### 모터 사이클 설정

```cpp
constexpr uint32_t MOTOR_CYCLE_ON_MS = 60000;   // ON 시간 (60초)
constexpr uint32_t MOTOR_CYCLE_OFF_MS = 60000;  // OFF 시간 (60초)
```

### 무게 센서 설정

`main/main.ino`에서 로드셀 설정:
```cpp
#define LOADCELL_CALIB_FACTOR   -7050.0f
#define LOADCELL_NOISE_THRESHOLD_G  2.0f  // 노이즈 필터 (2g 미만 무시)
```

---

## 🔍 네트워크 진단

시스템은 자동으로 네트워크 상태를 진단합니다:

### 진단 항목
1. **DHCP 연결**: IP 주소 할당 확인
2. **게이트웨이 연결**: LAN 게이트웨이 핑 테스트
3. **DNS 해석**: DNS 서버 응답 확인
4. **백엔드 연결**: API 서버 HTTP 연결 테스트

### 진단 결과
- ✅ **DIAG_SUCCESS**: 모든 테스트 통과
- ⚠️ **DIAG_PARTIAL_FAIL**: 일부 테스트 실패 (비중요)
- ❌ **DIAG_CRITICAL_FAIL**: 중요 테스트 실패

### 수동 진단
터치스크린에서 **b5** 버튼을 누르면 수동 진단을 실행할 수 있습니다.

---

## 💻 개발 환경

### 필수 라이브러리

```
hardware/
├── HX711-master/          # 로드셀 라이브러리
├── UIPEthernet/           # ENC28J60 이더넷 라이브러리
└── ...
```

### 빌드 설정

- **보드**: Arduino Mega 2560 (Mega), Arduino Nano (Nano)
- **CPU 속도**: 16 MHz
- **업로드 속도**: 115200 baud

### 시리얼 포트 설정

- **PC 통신**: Serial (115200 baud)
- **Nextion**: Serial2 (9600 baud)
- **RS485**: SoftwareSerial (57600 baud)

---

## 📁 프로젝트 구조

```
hardware/
├── main/
│   └── main.ino              # Arduino Mega 메인 코드
├── nano/
│   └── nano.ino              # Arduino Nano 자율 제어 코드
├── config.h                   # 시스템 설정 파일
├── NetworkDiagnosis.h/cpp     # 네트워크 진단 모듈
├── HX711-master/              # 로드셀 라이브러리
├── UIPEthernet/               # 이더넷 라이브러리
├── .gitignore                 # Git 제외 파일
└── README.md                  # 프로젝트 문서
```

### 주요 모듈

- **main.ino**: 메인 제어 로직, Nextion UI, 네트워크 통신
- **nano.ino**: 모터/히터/팬 자율 제어, 온도 관리
- **NetworkDiagnosis**: 네트워크 진단 및 상태 모니터링
- **config.h**: 시스템 전역 설정

---

## 🐛 문제 해결

### 네트워크 연결 실패

**증상**: 백엔드 서버에 연결되지 않음

**해결 방법**:
1. 네트워크 진단 실행 (버튼 b5)
2. ENC28J60 모듈 연결 확인
3. `config.h`의 IP 설정 확인
4. 라우터 DHCP 설정 확인

### 무게 측정 오류

**증상**: 무게가 정확하지 않거나 변동이 큼

**해결 방법**:
1. 시리얼 모니터에서 `t` 명령으로 영점 조정
2. 시리얼 모니터에서 `c` 명령으로 캘리브레이션
3. 로드셀 연결 확인 (DOUT, SCK 핀)
4. 컨테이너 오프셋 저장 (버튼 b4)

### 모터가 작동하지 않음

**증상**: 모터가 시작되지 않거나 중지됨

**해결 방법**:
1. Nano 보드 연결 확인
2. RS485 통신 확인 (시리얼 모니터)
3. 릴레이 모듈 연결 확인
4. 전원 공급 확인

### 온도가 올라가지 않음

**증상**: 목표 온도에 도달하지 않음

**해결 방법**:
1. NTC 센서 연결 확인 (A0, A1 핀)
2. 히터 릴레이 작동 확인
3. 온도 설정값 확인 (`TEMP_TARGET`, `TEMP_REHEAT`)

### Nextion 화면이 표시되지 않음

**증상**: 터치스크린에 아무것도 표시되지 않음

**해결 방법**:
1. Serial2 연결 확인 (TX2, RX2 핀)
2. 전원 공급 확인
3. Nextion 펌웨어 확인
4. 보드레이트 확인 (9600 baud)

---

## 📸 이미지

### 시스템 전체 사진
<div align="center">
  <img src="project-images/system-overview1.jpeg" alt="시스템 전체" width="45%" style="margin-right: 2%;" />
  <img src="project-images/system-overview2.jpeg" alt="시스템 전체" width="45%" />
</div>

### 터치스크린 UI
<div align="center">
  <img src="project-images/nextion-ui.jpeg" alt="터치스크린" width="60%" />
</div>

---

## 📝 라이선스

이 프로젝트는 MIT 라이선스를 따릅니다.

---

## 👥 기여

버그 리포트나 기능 제안은 이슈로 등록해주세요.

---

## 📞 문의

프로젝트 관련 문의사항이 있으시면 이슈를 생성해주세요.

---

<div align="center">

**한니비 - 친환경 음식물 처리 솔루션**

Made with ❤️ for a better environment

</div>
