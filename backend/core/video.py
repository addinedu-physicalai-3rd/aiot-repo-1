"""탑뷰 카메라 캡처 및 더미 프레임 폴백을 지원하는 MJPEG 스트림 제공 모듈."""

from __future__ import annotations

import asyncio
import logging
import threading
from datetime import datetime
from typing import AsyncGenerator, Callable

import cv2
import numpy as np

logger = logging.getLogger(__name__)


class VideoStreamManager:
    """USB /dev/videoN에서 프레임을 읽거나 합성 더미 프레임을 생성합니다."""

    def __init__(
        self,
        camera_index: int = 0,
        use_mock_camera: bool = True,
        width: int = 640,
        height: int = 480,
    ) -> None:
        self._camera_index = camera_index
        self._use_mock_camera = use_mock_camera
        self._width = width
        self._height = height
        self._cap: cv2.VideoCapture | None = None
        self._lock = threading.Lock()
        self._last_annotated: np.ndarray | None = None

    def start(self) -> None:
        if self._use_mock_camera:
            logger.info("VideoStreamManager running in dummy frame mode (USE_MOCK_CAMERA=true)")
            return

        cap = cv2.VideoCapture(self._camera_index)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            self._cap = cap
            logger.info("Opened USB camera index %d (%dx%d)", self._camera_index, self._width, self._height)
        else:
            cap.release()
            logger.warning(
                "Camera index %d unavailable; falling back to synthetic dummy frames.",
                self._camera_index,
            )

    def stop(self) -> None:
        with self._lock:
            if self._cap is not None:
                self._cap.release()
                self._cap = None

    def set_last_annotated_frame(self, frame: np.ndarray) -> None:
        with self._lock:
            self._last_annotated = frame.copy()

    def get_frame(self, status_text: str = "") -> np.ndarray:
        """카메라 BGR numpy 프레임 또는 합성 더미 프레임을 반환합니다."""
        with self._lock:
            if self._cap is not None and self._cap.isOpened():
                ok, frame = self._cap.read()
                if ok and frame is not None:
                    return frame
        return self._generate_dummy_frame(status_text=status_text)

    def _generate_dummy_frame(self, status_text: str = "") -> np.ndarray:
        frame = np.full((self._height, self._width, 3), (34, 23, 15), dtype=np.uint8)

        # 작업 영역 격자 표시
        for x in range(0, self._width, 40):
            cv2.line(frame, (x, 0), (x, self._height), (55, 42, 30), 1)
        for y in range(0, self._height, 40):
            cv2.line(frame, (0, y), (self._width, y), (55, 42, 30), 1)

        # 캘리브레이션 대상 작업 영역 ROI 사각형
        cv2.rectangle(frame, (120, 80), (520, 400), (248, 189, 56), 2)
        cv2.drawMarker(
            frame,
            (self._width // 2, self._height // 2),
            (180, 180, 180),
            cv2.MARKER_CROSS,
            18,
            1,
        )

        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        cv2.putText(
            frame,
            "AIoT SMART FACTORY - TOP-VIEW DUMMY CAMERA",
            (20, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (248, 250, 252),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            frame,
            f"TIME: {ts}",
            (20, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (180, 210, 240),
            1,
            cv2.LINE_AA,
        )
        if status_text:
            cv2.putText(
                frame,
                status_text,
                (20, self._height - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.56,
                (129, 230, 180),
                2,
                cv2.LINE_AA,
            )
        return frame

    def encode_jpeg(self, frame: np.ndarray, quality: int = 80) -> bytes:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            raise RuntimeError("Failed to JPEG-encode video frame.")
        return buf.tobytes()

    async def mjpeg_generator(
        self,
        status_provider: Callable[[], str],
        fps: float = 10.0,
        max_frames: int | None = None,
    ) -> AsyncGenerator[bytes, None]:
        """FastAPI StreamingResponse용 MJPEG 멀티파트 청크를 생성합니다."""
        interval = 1.0 / max(fps, 1.0)
        count = 0
        while max_frames is None or count < max_frames:
            with self._lock:
                annotated = self._last_annotated.copy() if self._last_annotated is not None else None
            frame = annotated if annotated is not None else self.get_frame(status_text=status_provider())
            jpg = self.encode_jpeg(frame)
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
            )
            count += 1
            if max_frames is not None and count >= max_frames:
                break
            await asyncio.sleep(interval)
