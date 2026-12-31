"""하드웨어 없이 MVP 테스트를 수행하기 위한 비전 감지기 인터페이스 및 MockDetector.

학습된 YOLO11n(.pt) 모델을 통합할 때는 BaseDetector를 상속해
detect() 메서드만 구현한 뒤 FastAPI 팩토리 설정에서 교체하면 됩니다.
"""

from __future__ import annotations

import random
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from typing import Literal

import cv2
import numpy as np

PredClass = Literal["good", "defect"]


@dataclass(frozen=True)
class DetectionResult:
    """이미지 픽셀 좌표 기준 단일 객체 검출 결과."""

    pred_class: PredClass
    confidence: float
    pixel_u: float
    pixel_v: float
    bbox: tuple[int, int, int, int]  # (x1, y1, x2, y2)


class BaseDetector(ABC):
    """탑뷰 객체 분류 및 위치 추정을 위한 추상 인터페이스."""

    @abstractmethod
    def detect(
        self,
        frame: np.ndarray,
        forced_class: PredClass | None = None,
        forced_uv: tuple[float, float] | None = None,
    ) -> list[DetectionResult]:
        """BGR 이미지 프레임에 추론을 수행하고 검출 객체 목록을 반환합니다."""

    def annotate(
        self,
        frame: np.ndarray,
        detections: list[DetectionResult],
        robot_xy: tuple[float, float] | None = None,
    ) -> np.ndarray:
        """프레임 복사본에 바운딩 박스, 중심점 (u, v), 라벨을 그립니다."""
        annotated = frame.copy()
        for det in detections:
            x1, y1, x2, y2 = det.bbox
            color = (60, 210, 90) if det.pred_class == "good" else (60, 70, 240)
            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)

            cu, cv_pt = int(round(det.pixel_u)), int(round(det.pixel_v))
            cv2.drawMarker(
                annotated,
                (cu, cv_pt),
                (0, 255, 255),
                markerType=cv2.MARKER_CROSS,
                markerSize=14,
                thickness=2,
            )

            label = f"{det.pred_class.upper()} {det.confidence:.2f} ({cu},{cv_pt})"
            cv2.putText(
                annotated,
                label,
                (max(8, x1), max(22, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                2,
                cv2.LINE_AA,
            )

            if robot_xy is not None:
                rx, ry = robot_xy
                cv2.putText(
                    annotated,
                    f"Robot XY: ({rx:.1f}, {ry:.1f}) mm",
                    (max(8, x1), min(annotated.shape[0] - 12, y2 + 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 230, 120),
                    1,
                    cv2.LINE_AA,
                )
        return annotated


class MockDetector(BaseDetector):
    """로컬 MVP / E2E 테스트용 결정적·랜덤 목업 감지기."""

    def __init__(
        self,
        default_class: PredClass | None = None,
        defect_probability: float = 0.5,
        seed: int | None = None,
    ) -> None:
        self._default_class = default_class
        self._defect_probability = defect_probability
        self._rng = random.Random(seed)
        self._queued: deque[tuple[PredClass | None, tuple[float, float] | None]] = deque()

    def enqueue(
        self,
        pred_class: PredClass | None = None,
        uv: tuple[float, float] | None = None,
    ) -> None:
        """다음 detect() 호출에서 반환할 특정 검출 결과를 큐에 추가합니다."""
        self._queued.append((pred_class, uv))

    def detect(
        self,
        frame: np.ndarray,
        forced_class: PredClass | None = None,
        forced_uv: tuple[float, float] | None = None,
    ) -> list[DetectionResult]:
        height, width = frame.shape[:2]

        q_class: PredClass | None = None
        q_uv: tuple[float, float] | None = None
        if self._queued:
            q_class, q_uv = self._queued.popleft()

        pred_class = forced_class or q_class or self._default_class
        if pred_class is None:
            pred_class = "defect" if self._rng.random() < self._defect_probability else "good"

        uv = forced_uv or q_uv
        if uv is not None:
            u, v = float(uv[0]), float(uv[1])
        else:
            # 캘리브레이션된 중앙 작업 영역 내부에 위치하도록 제한
            u = self._rng.uniform(width * 0.30, width * 0.70)
            v = self._rng.uniform(height * 0.25, height * 0.75)

        half_w, half_h = 36, 36
        x1 = max(0, int(round(u - half_w)))
        y1 = max(0, int(round(v - half_h)))
        x2 = min(width - 1, int(round(u + half_w)))
        y2 = min(height - 1, int(round(v + half_h)))

        confidence = round(self._rng.uniform(0.86, 0.99), 4)
        return [
            DetectionResult(
                pred_class=pred_class,
                confidence=confidence,
                pixel_u=round(u, 2),
                pixel_v=round(v, 2),
                bbox=(x1, y1, x2, y2),
            )
        ]
