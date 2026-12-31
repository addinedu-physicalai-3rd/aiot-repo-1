"""픽셀 (u, v) 좌표를 로봇 평면 (x, y)[mm] 좌표로 변환하는 호모그래피 유틸리티."""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

logger = logging.getLogger(__name__)

# 캘리브레이션 파일이 없을 때 사용하는 640x480 탑뷰 -> MeArm 작업 영역 기본 폴백 매핑
DEFAULT_PIXEL_CORNERS = np.array(
    [[120.0, 80.0], [520.0, 80.0], [520.0, 400.0], [120.0, 400.0]],
    dtype=np.float64,
)
DEFAULT_WORLD_CORNERS_MM = np.array(
    [[135.0, -55.0], [195.0, -55.0], [195.0, 55.0], [135.0, 55.0]],
    dtype=np.float64,
)


class HomographyMapper:
    """3x3 호모그래피 행렬(backend/vision/H.npy)을 로드하고 픽셀 좌표를 로봇 mm 좌표로 변환합니다."""

    def __init__(self, matrix_path: str | Path = "backend/vision/H.npy") -> None:
        self.matrix_path = Path(matrix_path)
        self.is_calibrated: bool = False
        self._matrix: np.ndarray = self._load_or_fallback()

    @property
    def matrix(self) -> np.ndarray:
        return self._matrix.copy()

    def _load_or_fallback(self) -> np.ndarray:
        if self.matrix_path.exists():
            mat = np.load(self.matrix_path)
            if mat.shape != (3, 3):
                raise ValueError(f"Expected 3x3 homography matrix at {self.matrix_path}, got {mat.shape}")
            self.is_calibrated = True
            logger.info("Loaded calibrated homography matrix from %s", self.matrix_path)
            return mat.astype(np.float64)

        self.is_calibrated = False
        logger.warning(
            "Homography file '%s' not found; using uncalibrated fallback workspace mapping. "
            "Run 'python -m backend.vision.calibrate_homography' on site to calibrate.",
            self.matrix_path,
        )
        return self.compute_homography(DEFAULT_PIXEL_CORNERS, DEFAULT_WORLD_CORNERS_MM)

    def reload(self) -> None:
        """디스크에서 호모그래피 행렬을 다시 불러옵니다."""
        self._matrix = self._load_or_fallback()

    def pixel_to_robot(self, u: float, v: float) -> tuple[float, float]:
        """이미지 픽셀 (u, v)를 로봇 작업대 평면 좌표 (x, y)[mm]로 투영합니다."""
        src = np.array([[[float(u), float(v)]]], dtype=np.float64)
        dst = cv2.perspectiveTransform(src, self._matrix)
        x_mm = float(dst[0, 0, 0])
        y_mm = float(dst[0, 0, 1])
        return x_mm, y_mm

    @staticmethod
    def compute_homography(
        pixel_points: Sequence[Sequence[float]] | np.ndarray,
        world_points_mm: Sequence[Sequence[float]] | np.ndarray,
    ) -> np.ndarray:
        """4개 이상의 대응점 (u, v)와 (x, y) 쌍으로 3x3 호모그래피 행렬을 계산합니다."""
        src = np.asarray(pixel_points, dtype=np.float64)
        dst = np.asarray(world_points_mm, dtype=np.float64)
        if src.shape != dst.shape or src.ndim != 2 or src.shape[0] < 4 or src.shape[1] != 2:
            raise ValueError("Provide at least 4 matching 2D points: shape (N>=4, 2).")

        matrix, _ = cv2.findHomography(src, dst, method=0)
        if matrix is None:
            raise RuntimeError("Failed to compute homography matrix (points may be collinear).")
        return matrix.astype(np.float64)

    @classmethod
    def compute_and_save(
        cls,
        pixel_points: Sequence[Sequence[float]] | np.ndarray,
        world_points_mm: Sequence[Sequence[float]] | np.ndarray,
        output_path: str | Path = "backend/vision/H.npy",
    ) -> np.ndarray:
        """호모그래피 행렬을 계산해 .npy 파일로 저장합니다."""
        matrix = cls.compute_homography(pixel_points, world_points_mm)
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        np.save(out, matrix)
        return matrix
