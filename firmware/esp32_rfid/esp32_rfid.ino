/*
 * AIoT 스마트 팩토리 — Node 3 ESP32 RFID 단말 펌웨어 (MQTT)
 *
 * 필수 Arduino 라이브러리:
 *   - WiFi (ESP32 코어 내장)
 *   - SPI  (ESP32 코어 내장)
 *   - MFRC522 (GithubCommunity)
 *   - PubSubClient (Nick O'Leary)
 *
 * ============================================================================
 * 핀 배치 가이드 (ESP32 VSPI <-> RFID-RC522)
 * ============================================================================
 *   RC522 3.3V  -> ESP32 3V3   (*** 5V/VIN 절대 금지 — RC522 손상 ***)
 *   RC522 GND   -> ESP32 GND
 *   RC522 SDA   -> ESP32 GPIO 5  (SS)
 *   RC522 SCK   -> ESP32 GPIO 18
 *   RC522 MOSI  -> ESP32 GPIO 23
 *   RC522 MISO  -> ESP32 GPIO 19
 *   RC522 RST   -> ESP32 GPIO 22
 *
 * 선택 상태 표시 장치:
 *   내장 LED -> GPIO 2 (대부분의 ESP32 DevKit 보드)
 *   (선택: 외부 초록/빨강 LED 또는 부저를 GPIO 25/26/27에 연결)
 * ============================================================================
 *
 * MQTT 토픽 (Mosquitto 브로커: <UBUNTU_IP>:1883):
 *   발행(Publish)   -> factory/rfid/scan      : {"uid":"A1B2C3D4"}
 *   구독(Subscribe) <- factory/rfid/feedback  : AUTH_OK | DENIED | REG_WAIT | REG_OK
 *
 * 시리얼 모니터 (115200 bps, Newline):
 *   실물 카드 없이 "TEST_RFID"를 입력하면 {"uid":"TEST0001"}를 발행합니다.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <SPI.h>
#include <MFRC522.h>
#include <PubSubClient.h>
#include "secrets.h"

// ===== 1. Wi-Fi 및 MQTT 브로커 설정 (WIFI_SSID, WIFI_PASSWORD, MQTT_HOST는 secrets.h) =====
const uint16_t MQTT_PORT   = 1883;
const char* MQTT_CLIENT_ID = "smartfactory-esp32-rfid";

const char* TOPIC_RFID_SCAN     = "factory/rfid/scan";
const char* TOPIC_RFID_FEEDBACK = "factory/rfid/feedback";

// ===== 2. 핀 정의 =====
constexpr uint8_t PIN_RFID_SS  = 5;
constexpr uint8_t PIN_RFID_RST = 22;
constexpr uint8_t PIN_LED      = 2;  // ESP32 내장 LED

// ===== 3. 타이밍 및 중복 인식 방지 =====
constexpr uint32_t CARD_COOLDOWN_MS    = 1500;
constexpr uint32_t MQTT_RETRY_MS       = 3000;
constexpr uint32_t SERIAL_BAUDRATE     = 115200;

WiFiClient g_wifiClient;
PubSubClient g_mqtt(g_wifiClient);
MFRC522 g_rfid(PIN_RFID_SS, PIN_RFID_RST);

uint32_t g_lastCardMs = 0;
uint32_t g_lastMqttRetryMs = 0;
char g_lastUid[32] = "";

// 비블로킹 피드백 LED 점멸 상태
uint8_t g_fbTogglesRemaining = 0;
uint32_t g_fbPeriodMs = 150;
uint32_t g_lastFbToggleMs = 0;
bool g_fbLedLevel = false;

void startFeedbackBlink(uint8_t toggleCount, uint32_t periodMs) {
  g_fbTogglesRemaining = toggleCount;
  g_fbPeriodMs = periodMs;
  g_lastFbToggleMs = millis();
  g_fbLedLevel = true;
  digitalWrite(PIN_LED, HIGH);
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  char msg[64];
  unsigned int copyLen = (length < sizeof(msg) - 1) ? length : (sizeof(msg) - 1);
  memcpy(msg, payload, copyLen);
  msg[copyLen] = '\0';

  Serial.print(F("[MQTT IN] "));
  Serial.print(topic);
  Serial.print(F(" -> "));
  Serial.println(msg);

  if (strcmp(topic, TOPIC_RFID_FEEDBACK) != 0) {
    return;
  }

  if (strcmp(msg, "AUTH_OK") == 0) {
    startFeedbackBlink(4, 150);  // 깔끔하게 2회 점멸
  } else if (strcmp(msg, "DENIED") == 0) {
    startFeedbackBlink(8, 70);   // 오류 4회 빠른 점멸
  } else if (strcmp(msg, "REG_WAIT") == 0) {
    startFeedbackBlink(6, 250);  // 등록 대기 느린 점멸
  } else if (strcmp(msg, "REG_OK") == 0) {
    startFeedbackBlink(4, 120);  // 등록 완료 확인 점멸
  }
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }
  Serial.print(F("[WiFi] Connecting to "));
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();
  Serial.print(F("[WiFi] Connected! IP: "));
  Serial.println(WiFi.localIP());
}

void ensureMqttConnected(uint32_t nowMs) {
  if (g_mqtt.connected()) {
    return;
  }
  if (nowMs - g_lastMqttRetryMs < MQTT_RETRY_MS) {
    return;
  }
  g_lastMqttRetryMs = nowMs;

  Serial.print(F("[MQTT] Connecting to "));
  Serial.print(MQTT_HOST);
  Serial.print(':');
  Serial.println(MQTT_PORT);

  if (g_mqtt.connect(MQTT_CLIENT_ID)) {
    Serial.println(F("[MQTT] Connected!"));
    g_mqtt.subscribe(TOPIC_RFID_FEEDBACK);
    Serial.print(F("[MQTT] Subscribed: "));
    Serial.println(TOPIC_RFID_FEEDBACK);
  } else {
    Serial.print(F("[MQTT] Failed, rc="));
    Serial.println(g_mqtt.state());
  }
}

void publishRfidUid(const char* uid) {
  if (!g_mqtt.connected()) {
    Serial.println(F("[MQTT] Not connected; scan dropped."));
    return;
  }
  char payload[64];
  snprintf(payload, sizeof(payload), "{\"uid\":\"%s\"}", uid);
  bool ok = g_mqtt.publish(TOPIC_RFID_SCAN, payload);
  Serial.print(F("[MQTT OUT] "));
  Serial.print(TOPIC_RFID_SCAN);
  Serial.print(F(" -> "));
  Serial.print(payload);
  Serial.println(ok ? F(" (OK)") : F(" (FAIL)"));
}

void pollRfid(uint32_t nowMs) {
  if (!g_rfid.PICC_IsNewCardPresent() || !g_rfid.PICC_ReadCardSerial()) {
    return;
  }

  char uidHex[32] = "";
  size_t pos = 0;
  for (byte i = 0; i < g_rfid.uid.size && (pos + 2) < sizeof(uidHex); ++i) {
    pos += snprintf(uidHex + pos, sizeof(uidHex) - pos, "%02X", g_rfid.uid.uidByte[i]);
  }

  g_rfid.PICC_HaltA();
  g_rfid.PCD_StopCrypto1();

  // 쿨다운 시간 내 동일 카드 중복 인식 무시
  if (strcmp(uidHex, g_lastUid) == 0 && (nowMs - g_lastCardMs) < CARD_COOLDOWN_MS) {
    return;
  }
  strncpy(g_lastUid, uidHex, sizeof(g_lastUid) - 1);
  g_lastUid[sizeof(g_lastUid) - 1] = '\0';
  g_lastCardMs = nowMs;

  publishRfidUid(uidHex);
}

void pollSerialDebug() {
  if (Serial.available() <= 0) {
    return;
  }
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "TEST_RFID") {
    publishRfidUid("TEST0001");
  }
}

void updateFeedbackLed(uint32_t nowMs) {
  if (g_fbTogglesRemaining == 0) {
    return;
  }
  if (nowMs - g_lastFbToggleMs >= g_fbPeriodMs) {
    g_lastFbToggleMs = nowMs;
    g_fbLedLevel = !g_fbLedLevel;
    digitalWrite(PIN_LED, g_fbLedLevel ? HIGH : LOW);
    --g_fbTogglesRemaining;
    if (g_fbTogglesRemaining == 0) {
      digitalWrite(PIN_LED, LOW);
    }
  }
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  Serial.begin(SERIAL_BAUDRATE);
  delay(200);
  Serial.println(F("ESP32 RFID MQTT Terminal Starting..."));

  SPI.begin();
  g_rfid.PCD_Init();
  Serial.println(F("[RFID] MFRC522 initialized (SS=GPIO5, RST=GPIO22)"));

  connectWiFi();

  g_mqtt.setServer(MQTT_HOST, MQTT_PORT);
  g_mqtt.setCallback(onMqttMessage);
}

void loop() {
  uint32_t nowMs = millis();

  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }
  ensureMqttConnected(nowMs);
  g_mqtt.loop();

  pollRfid(nowMs);
  pollSerialDebug();
  updateFeedbackLed(nowMs);
}
