# Firmware — Node 2 ESP32 AGV (불량 폐기 라인트레이서)

불량품 적재·폐기·복귀를 담당하는 Node 2(ESP32 #1) 펌웨어 작업 디렉토리입니다.

## MQTT 토픽 규격 (`<Ubuntu IP>:1883`)
- 구독(`Sub`): `factory/agv/cmd` → `{"mission_id": 1, "action": "DUMP" | "STOP"}`
- 발행(`Pub`): `factory/agv/status` → `{"mission_id": 1, "state": "DOCKED|TO_DUMP|DUMPING|RETURNING|RETURNED|ERROR"}`
- 발행(`Pub`, LWT): `factory/agv/online` → `"ONLINE"` / `"OFFLINE"`

## 주의 사항
- Wi-Fi SSID/비밀번호와 브로커 IP는 `secrets.h`(gitignore 적용)로 분리하는 것을 권장합니다.
- IR 라인 센서는 Wi-Fi 사용 시 ADC2 핀 충돌을 피하기 위해 ADC1(GPIO 32~39)에 연결하세요.
- L298N 모터 전원과 ESP32 전원은 분리하고 공통 GND로 연결하세요.
