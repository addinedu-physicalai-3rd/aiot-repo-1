/*
 * AIoT 스마트 팩토리 — Node 1 Arduino Uno 스텁 펌웨어 (4축 로봇팔 전용)
 *
 * 목적:
 *   외부 하드웨어 연결 전에 4축 로봇팔 USB 시리얼 통신(115200 bps, '\n' 구분)을 검증하는 스텁.
 *   RFID-RC522는 별도의 Node 3(ESP32 MQTT)에서 처리합니다.
 *   우노의 2KB SRAM 안정성을 위해 동적 String 대신 고정 크기 char 버퍼와 비블로킹 millis() 타이머를 사용합니다.
 *
 * ============================================================================
 * 핀 배치 가이드 (추후 실물 하드웨어 연결 시 기준)
 * ============================================================================
 * 1) 4축 서보 (반드시 외부 5V 전원 사용 + 우노와 공통 GND 연결):
 *    - 베이스(Base) 서보     : D3
 *    - 어깨(Shoulder) 서보   : D5
 *    - 팔꿈치(Elbow) 서보    : D6
 *    - 그리퍼(Gripper) 서보  : D9
 *
 * 2) 선택 안전·표시 장치 확장:
 *    - 비상정지(E-STOP) 버튼 : D2 (INPUT_PULLUP, 외부 인터럽트)
 *    - 5V 릴레이 차단 제어   : D7 (서보 전원 레일 물리 차단)
 *    - 부저 / 상태 LED       : D8
 *    - 온도 센서             : A0
 * ============================================================================
 *
 * PC -> Uno 명령:
 *   HB
 *   UNLOCK
 *   LOCK
 *   MOVE,<base>,<shoulder>,<elbow>,<gripper>
 *   ESTOP
 *   RESET
 *
 * Uno -> PC 응답 / 이벤트:
 *   STAT,<state>,<temp>
 *   DONE
 *   EVT,ESTOP,<reason>
 *   EVT,RESET_OK
 */

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// TODO(HW): 실물 서보 배선 시 주석 해제
// #include <Servo.h>
// constexpr uint8_t PIN_SERVO_BASE     = 3;
// constexpr uint8_t PIN_SERVO_SHOULDER = 5;
// constexpr uint8_t PIN_SERVO_ELBOW    = 6;
// constexpr uint8_t PIN_SERVO_GRIPPER  = 9;
// constexpr uint8_t PIN_ESTOP_BTN      = 2;
// constexpr uint8_t PIN_RELAY_POWER    = 7;
// constexpr uint8_t PIN_BUZZER         = 8;
// constexpr uint8_t PIN_TEMP_SENSOR    = A0;

constexpr uint32_t SERIAL_BAUDRATE = 115200;
constexpr uint32_t STAT_INTERVAL_MS = 1000;
constexpr uint32_t SIMULATED_MOVE_MS = 350;
constexpr uint32_t HB_TIMEOUT_MS = 2500;
constexpr size_t RX_BUF_SIZE = 96;

enum ArmState : uint8_t {
  STATE_LOCKED = 0,
  STATE_IDLE,
  STATE_MOVING,
  STATE_ESTOP
};

ArmState g_state = STATE_LOCKED;
char g_rxBuf[RX_BUF_SIZE];
size_t g_rxLen = 0;

// 현재 및 목표 관절 각도(도)
int g_curAngles[4] = {90, 60, 70, 35};
int g_tgtAngles[4] = {90, 60, 70, 35};

// 비블로킹 millis() 타임스탬프
uint32_t g_lastStatMs = 0;
uint32_t g_lastLedToggleMs = 0;
uint32_t g_lastHeartbeatMs = 0;
uint32_t g_moveStartMs = 0;
bool g_ledLevel = false;
bool g_hbSeen = false;

const char* stateToString(ArmState st) {
  switch (st) {
    case STATE_LOCKED: return "LOCKED";
    case STATE_IDLE:   return "IDLE";
    case STATE_MOVING: return "MOVING";
    case STATE_ESTOP:  return "ESTOP";
    default:           return "UNKNOWN";
  }
}

float readTemperatureC() {
  // TODO(HW): A0 핀 NTC/TMP36 실제 온도 측정값으로 교체
  return 26.5f;
}

void cutServoPowerRelay(bool cutOff) {
  // TODO(HW): E-STOP 시 PIN_RELAY_POWER를 제어해 외부 5V 서보 전원을 물리 차단
  (void)cutOff;
}

void sendStat() {
  Serial.print(F("STAT,"));
  Serial.print(stateToString(g_state));
  Serial.print(',');
  Serial.println(readTemperatureC(), 1);
}

void triggerEstop(const char* reason) {
  g_state = STATE_ESTOP;
  cutServoPowerRelay(true);
  // TODO(HW): PIN_BUZZER 경보 패턴 출력
  Serial.print(F("EVT,ESTOP,"));
  Serial.println(reason);
  sendStat();
}

bool parseMoveCommand(char* args, int outAngles[4]) {
  char* token = strtok(args, ",");
  for (int i = 0; i < 4; ++i) {
    if (token == nullptr) {
      return false;
    }
    int val = atoi(token);
    if (val < 0 || val > 180) {
      return false;
    }
    outAngles[i] = val;
    token = strtok(nullptr, ",");
  }
  return true;
}

void handleCommand(char* line) {
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  if (strcmp(line, "HB") == 0) {
    g_lastHeartbeatMs = millis();
    g_hbSeen = true;
    return;
  }

  if (strcmp(line, "ESTOP") == 0) {
    triggerEstop("CMD_ESTOP");
    return;
  }

  if (strcmp(line, "RESET") == 0) {
    // TODO(HW): 복귀 전 물리 E-STOP 버튼 해제 및 온도 안전 여부 확인
    g_state = STATE_LOCKED;
    cutServoPowerRelay(false);
    Serial.println(F("EVT,RESET_OK"));
    sendStat();
    return;
  }

  if (g_state == STATE_ESTOP) {
    sendStat();
    return;
  }

  if (strcmp(line, "UNLOCK") == 0) {
    g_state = STATE_IDLE;
    cutServoPowerRelay(false);
    sendStat();
    return;
  }

  if (strcmp(line, "LOCK") == 0) {
    g_state = STATE_LOCKED;
    sendStat();
    return;
  }

  if (strncmp(line, "MOVE,", 5) == 0) {
    if (g_state != STATE_IDLE) {
      sendStat();
      return;
    }
    int parsed[4];
    if (parseMoveCommand(line + 5, parsed)) {
      for (int i = 0; i < 4; ++i) {
        g_tgtAngles[i] = parsed[i];
      }
      g_state = STATE_MOVING;
      g_moveStartMs = millis();
      // TODO(HW): D3/D5/D6/D9 서보를 g_tgtAngles까지 20ms 간격 선형 보간 이동 시작
    }
    return;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      g_rxBuf[g_rxLen] = '\0';
      handleCommand(g_rxBuf);
      g_rxLen = 0;
    } else if (g_rxLen < RX_BUF_SIZE - 1) {
      g_rxBuf[g_rxLen++] = c;
    } else {
      // 버퍼 오버플로우 방지: 비정상적으로 긴 입력 줄 폐기
      g_rxLen = 0;
    }
  }
}

void updateMotionStub(uint32_t nowMs) {
  if (g_state != STATE_MOVING) {
    return;
  }
  // TODO(HW): 고정 타이머 대신 20ms 단위 Servo.write() 보간 루프로 교체
  if (nowMs - g_moveStartMs >= SIMULATED_MOVE_MS) {
    for (int i = 0; i < 4; ++i) {
      g_curAngles[i] = g_tgtAngles[i];
    }
    g_state = STATE_IDLE;
    Serial.println(F("DONE"));
  }
}

void updateStatusLed(uint32_t nowMs) {
  if (g_state == STATE_IDLE) {
    digitalWrite(LED_BUILTIN, HIGH);
    return;
  }

  uint32_t periodMs = 800;  // LOCKED: 느린 점멸
  if (g_state == STATE_MOVING) {
    periodMs = 120;         // MOVING: 빠른 점멸
  } else if (g_state == STATE_ESTOP) {
    periodMs = 60;          // ESTOP: 긴급 고속 점멸
  }

  if (nowMs - g_lastLedToggleMs >= periodMs) {
    g_lastLedToggleMs = nowMs;
    g_ledLevel = !g_ledLevel;
    digitalWrite(LED_BUILTIN, g_ledLevel ? HIGH : LOW);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // TODO(HW): 서보 4개(D3, D5, D6, D9) attach, PIN_RELAY_POWER(D7) 설정,
  // PIN_ESTOP_BTN(D2) 인터럽트 연결

  Serial.begin(SERIAL_BAUDRATE);
  uint32_t nowMs = millis();
  g_lastStatMs = nowMs;
  g_lastHeartbeatMs = nowMs;
  sendStat();
}

void loop() {
  uint32_t nowMs = millis();

  pollSerial();
  updateMotionStub(nowMs);
  updateStatusLed(nowMs);

  // 1000ms 주기 STAT 텔레메트리 송신
  if (nowMs - g_lastStatMs >= STAT_INTERVAL_MS) {
    g_lastStatMs = nowMs;
    sendStat();
  }

  // TODO(HW): 필요 시 하트비트 타임아웃 E-STOP 활성화:
  // if (g_hbSeen && g_state != STATE_ESTOP && (nowMs - g_lastHeartbeatMs > HB_TIMEOUT_MS)) {
  //   triggerEstop("HB_TIMEOUT");
  // }
}
