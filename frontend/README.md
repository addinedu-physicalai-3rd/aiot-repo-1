# Frontend — PyQt6 관제 대시보드

백엔드 FastAPI 서버(`http://<Ubuntu IP>:8000`)와 REST · WebSocket · MJPEG · `/images`로 연동되는 PyQt6 관제 대시보드 작업 디렉토리입니다.

## 연동 엔드포인트
- 상태/제어 REST: `GET /status`, `GET/POST/PATCH/DELETE /admins`, `GET /logs`, `PATCH /logs/{id}/false-positive`, `POST /rfid/register-mode`, `POST /safety/estop`, `POST /safety/reset`
- 실시간 텔레메트리: `WS /ws/telemetry`
- 실시간 탑뷰 영상: `GET /video_feed` (MJPEG)
- 저장 이미지 조회: `GET /images/<filename>`

## 실행 팁
- 코드 상단에 `SERVER_HOST = "192.168.0.11:8000"`처럼 변수 1줄로 분리해 두면 원격 실행과 우분투 로컬(`127.0.0.1:8000`) 실행을 쉽게 전환할 수 있습니다.
