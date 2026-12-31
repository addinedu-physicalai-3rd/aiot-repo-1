# AIoT 스마트 팩토리 — 백엔드 · 비전/IK · 인프라 프로젝트 (v3: 3-Node 분리)

5인 팀 프로젝트(5일 MVP)용 **우분투 호스트 기반 백엔드 + Docker Compose 인프라(Mosquitto, MySQL 8) + 평행사변형 4축 IK 솔버 + 비전/호모그래피 모듈 + Arduino Uno 로봇팔 스텁 + ESP32 RFID MQTT 펌웨어**입니다.

> **v3 아키텍처 변경 사항:** RFID 단말을 별도 **Node 3 ESP32(MQTT)**로 분리했습니다.
> - **Node 1 (Arduino Uno, USB Serial)**: 4축 로봇팔 제어 전용
> - **Node 2 (ESP32, MQTT)**: 라인트레이서 AGV
> - **Node 3 (ESP32, MQTT)**: RFID-RC522 인증·등록 단말

---

## 1. 디렉토리 구조 및 역할별 작업 위치

```text
aiot-repo-1/
├── frontend/                  # PyQt6 관제 대시보드
├── backend/                   # FastAPI 중앙 서버 + FSM + DB + 통신
│   ├── api/  comms/  core/  db/  models/
│   ├── kinematics/            # 평행사변형 4축 IK/FK 솔버
│   └── vision/                # 비전 감지기 인터페이스 · 호모그래피 캘리브레이션
├── firmware/
│   ├── uno_arm_stub/          # Node 1: Arduino Uno (4축 로봇팔 전용)
│   ├── esp32_agv/             # Node 2: ESP32 #1 (불량 폐기 AGV)
│   └── esp32_rfid/            # Node 3: ESP32 #2 (관리자 RFID-RC522)
├── infra/                     # Docker 설정 (mosquitto.conf, init.sql)
├── storage/images/            # 추론 이미지 로컬 저장소 (/images StaticFiles)
├── tests/                     # 유닛 테스트 + Mock E2E 통합 테스트
└── docs/                      # 아키텍처 문서 (aiot_v2.html, architecture_3tier.drawio)
```

---

## 2. 아키텍처 및 실행 경계 (3-Node + Cam)

| 실행 구역 | 구성 요소 | 포트 / 경로 |
|---|---|---|
| **Edge Hardware (3-Node + Cam)** | **Node 1:** Arduino Uno (4축 로봇팔 전용)<br>**Node 2:** ESP32 라인트레이서 AGV (MQTT)<br>**Node 3:** ESP32 RFID-RC522 단말 (MQTT)<br>**Cam:** 고정 탑뷰 USB 웹캠 | USB Serial `/dev/ttyACM0` (115200 bps)<br>Wi-Fi → MQTT `:1883`<br>Wi-Fi → MQTT `:1883`<br>USB `/dev/video0` |
| **Ubuntu Host 로컬 실행** | FastAPI 서버, Vision/IK 모듈, `pyserial`, 로컬 이미지 저장소 | `0.0.0.0:8000`, `./storage/images/` |
| **Docker Compose (인프라 2종)** | `eclipse-mosquitto:2` (AGV + RFID MQTT 브로커)<br>`mysql:8` (볼륨 영구 저장 + `init.sql`) | `0.0.0.0:1883:1883`<br>`127.0.0.1:3306:3306` |
| **Remote / Local Client** | PyQt6 관제 대시보드 (원격 노트북 ↔ 로컬 전환) | `http://<우분투IP>:8000` (REST · WS · MJPEG · `/images`) |

### 통신 프로토콜 요약
- **Node 1 Arduino Uno USB Serial (`ARM_SERIAL_PORT`, `115200 bps`, `\n` 종료):**
  - `PC → Uno`: `HB` (500ms), `UNLOCK`, `LOCK`, `MOVE,b,s,e,g`, `ESTOP`, `RESET`
  - `Uno → PC`: `STAT,<state>,<temp>`, `DONE`, `EVT,ESTOP,<reason>`, `EVT,RESET_OK`
- **Node 2 AGV MQTT (`<우분투IP>:1883`, 익명 접속 허용):**
  - `factory/agv/cmd` *(Backend → AGV)*: `{"mission_id": 1, "action": "DUMP" | "STOP"}`
  - `factory/agv/status` *(AGV → Backend)*: `{"mission_id": 1, "state": "DOCKED|TO_DUMP|DUMPING|RETURNING|RETURNED|ERROR"}`
  - `factory/agv/online` *(AGV → Backend, LWT)*: `"ONLINE"` / `"OFFLINE"`
- **Node 3 RFID MQTT (`<우분투IP>:1883`, 익명 접속 허용):**
  - `factory/rfid/scan` *(RFID → Backend)*: `{"uid": "TEST0001"}` *(순수 문자열 `"TEST0001"`도 허용)*
  - `factory/rfid/feedback` *(Backend → RFID)*: `AUTH_OK` | `DENIED` | `REG_WAIT` | `REG_OK`

---

## 3. Ubuntu 초기 설정 및 실행 가이드

### ① 방화벽 포트 개방 (AGV/RFID ESP32 · 원격 대시보드 접속용)
```bash
sudo ufw allow 1883/tcp
sudo ufw allow 8000/tcp
sudo ufw status
```

### ② 환경변수 파일 준비
```bash
cp .env.example .env
```
- 실물 서보·웹캠 없이 테스트할 때는 `.env`의 `MOCK_SERIAL=true`, `USE_MOCK_CAMERA=true` 기본값을 유지합니다.
- 아두이노 우노 연결 시 `MOCK_SERIAL=false`, `ARM_SERIAL_PORT=/dev/ttyACM0`로 변경합니다.

### ③ Docker Compose 인프라 실행 (Mosquitto + MySQL 8)
```bash
docker compose up -d
docker compose ps
```
- 최초 기동 시 `infra/mysql/init.sql`이 자동 실행되어 `admins`, `inspection_logs` 테이블과 초기 관리자 `TEST0001`을 생성합니다.

### ④ FastAPI 중앙 서버 실행 (Ubuntu Host 네이티브)
```bash
uvicorn backend.main:app --host 0.0.0.0 --port 8000 --reload
```
- Swagger UI: `http://localhost:8000/docs`
- Mock RFID 트리거(`MOCK_MQTT=true` 또는 `MOCK_SERIAL=true` 전용): `POST http://localhost:8000/debug/mock-rfid` (`{"uid": "TEST0001"}`)
- 실시간 MJPEG 영상: `http://localhost:8000/video_feed`
- 실시간 WebSocket 텔레메트리: `ws://localhost:8000/ws/telemetry`
- 정적 이미지 서빙: `http://localhost:8000/images/<filename>`

---

## 4. 테스트 및 검증 명령

### ① 유닛 테스트 (IK-FK + 로봇팔 시리얼 + AGV/RFID MQTT + FSM)
```bash
pytest -v
```

### ② Mock E2E 통합 테스트 (Docker 인프라 + FastAPI 실행 상태에서 수행)
```bash
python tests/test_e2e_mock.py
```
검증 흐름:
`MQTT factory/rfid/scan (TEST0001)` → `MQTT factory/rfid/feedback AUTH_OK & UNLOCK(IDLE)` → `불량 비전 분류 3회` → `DB 로그 & 로컬 이미지 파일(/images HTTP 200) 확인` → `WAITING_AGV & AGV MQTT DUMP 수신` → `가짜 AGV RETURNED 발행` → `defect_count=0 & IDLE 복귀`

### ③ 현장 4점 클릭 호모그래피 캘리브레이션
```bash
python -m backend.vision.calibrate_homography --source 0 --output backend/vision/H.npy
```

---

## 5. 엣지 펌웨어
- **Node 1 로봇팔 스텁**: [`firmware/uno_arm_stub/uno_arm_stub.ino`](firmware/uno_arm_stub/uno_arm_stub.ino)
  - 서보 4개: `D3, D5, D6, D9` (외부 5V 전원 + 공통 GND)
- **Node 3 RFID 단말 (ESP32 MQTT)**: [`firmware/esp32_rfid/esp32_rfid.ino`](firmware/esp32_rfid/esp32_rfid.ino)
  - RC522 배선: `3V3`(5V 금지), `GND`, `SDA(GPIO5)`, `SCK(GPIO18)`, `MOSI(GPIO23)`, `MISO(GPIO19)`, `RST(GPIO22)`
  - 시리얼 모니터(`115200`)에서 `TEST_RFID` 입력 시 실물 카드 없이도 `factory/rfid/scan`으로 `{"uid":"TEST0001"}` 발행 테스트 가능
