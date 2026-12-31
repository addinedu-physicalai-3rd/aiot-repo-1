"""대화형 4점 클릭 호모그래피 캘리브레이션 도구.

사용 예시:
    # 고정 탑뷰 USB 웹캠(/dev/video0) 기준
    python -m backend.vision.calibrate_homography --source 0 --output backend/vision/H.npy

    # 저장된 샘플 탑뷰 이미지 기준
    python -m backend.vision.calibrate_homography --image sample_topview.jpg --output backend/vision/H.npy

    # 실제 4개 꼭짓점 좌표(mm, 좌상;우상;우하;좌하) 직접 지정
    python -m backend.vision.calibrate_homography --source 0 --world-points "135,-55;195,-55;195,55;135,55"
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np

from backend.vision.homography import DEFAULT_WORLD_CORNERS_MM, HomographyMapper


def parse_world_points(spec: str) -> np.ndarray:
    """세미콜론으로 구분된 'x,y;x,y;x,y;x,y' 문자열을 (4, 2) float64 배열로 파싱합니다."""
    pairs = [item.strip() for item in spec.split(";") if item.strip()]
    if len(pairs) != 4:
        raise ValueError(f"Expected exactly 4 world points, got {len(pairs)} from '{spec}'.")
    coords: list[list[float]] = []
    for pair in pairs:
        parts = pair.split(",")
        if len(parts) != 2:
            raise ValueError(f"Invalid coordinate pair '{pair}'. Expected 'x,y'.")
        coords.append([float(parts[0]), float(parts[1])])
    return np.asarray(coords, dtype=np.float64)


def make_demo_frame(width: int = 640, height: int = 480) -> np.ndarray:
    """카메라나 이미지가 없을 때 사용할 합성 캘리브레이션 타겟 이미지를 생성합니다."""
    img = np.full((height, width, 3), 28, dtype=np.uint8)
    for x in range(0, width, 40):
        cv2.line(img, (x, 0), (x, height), (50, 50, 55), 1)
    for y in range(0, height, 40):
        cv2.line(img, (0, y), (width, y), (50, 50, 55), 1)
    cv2.rectangle(img, (120, 80), (520, 400), (0, 210, 255), 2)
    cv2.putText(
        img,
        "DEMO CALIBRATION MAT - Click 4 yellow corners (TL->TR->BR->BL)",
        (35, 35),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (230, 240, 255),
        1,
        cv2.LINE_AA,
    )
    return img


def run_calibration(
    world_points: np.ndarray,
    output_path: Path,
    source: int | None = 0,
    image_path: Path | None = None,
    demo: bool = False,
) -> None:
    """OpenCV 창을 띄워 4점 클릭을 입력받고 호모그래피 행렬 H.npy를 계산·저장합니다."""
    cap: cv2.VideoCapture | None = None
    static_frame: np.ndarray | None = None

    if demo:
        static_frame = make_demo_frame()
    elif image_path is not None:
        static_frame = cv2.imread(str(image_path))
        if static_frame is None:
            raise FileNotFoundError(f"Could not read sample image: {image_path}")
    else:
        assert source is not None
        cap = cv2.VideoCapture(source)
        if not cap.isOpened():
            raise RuntimeError(
                f"Failed to open camera source {source}. Use --image <path> or --demo instead."
            )

    clicked: list[tuple[int, int]] = []
    window_name = "4-Point Homography Calibration (Click 4 corners | r: reset | s/Enter: save | q: quit)"

    def on_mouse(event: int, x: int, y: int, _flags: int, _param: object) -> None:
        if event == cv2.EVENT_LBUTTONDOWN and len(clicked) < 4:
            clicked.append((x, y))
            idx = len(clicked) - 1
            wx, wy = world_points[idx]
            print(f"[Point {idx + 1}/4] Pixel=({x}, {y}) -> World=({wx:.1f}, {wy:.1f}) mm")

    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window_name, on_mouse)

    try:
        while True:
            if static_frame is not None:
                frame = static_frame.copy()
            else:
                assert cap is not None
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError("Failed to read frame from camera.")

            # 안내 문구 및 클릭한 꼭짓점 표시
            if len(clicked) < 4:
                wx, wy = world_points[len(clicked)]
                prompt = f"Click point {len(clicked) + 1}/4 -> World ({wx:.1f}, {wy:.1f}) mm"
            else:
                prompt = "4 points selected! Press 's' or ENTER to save, 'r' to reset."

            cv2.putText(
                frame,
                prompt,
                (14, frame.shape[0] - 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (80, 255, 160),
                2,
                cv2.LINE_AA,
            )

            for idx, (px, py) in enumerate(clicked):
                wx, wy = world_points[idx]
                cv2.circle(frame, (px, py), 6, (0, 220, 255), -1)
                cv2.putText(
                    frame,
                    f"P{idx + 1}({wx:.0f},{wy:.0f})",
                    (px + 8, py - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 220, 255),
                    1,
                    cv2.LINE_AA,
                )

            if len(clicked) == 4:
                pts = np.array(clicked, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(frame, [pts], isClosed=True, color=(0, 255, 120), thickness=2)

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(30) & 0xFF

            if key in (ord("q"), 27):  # q 또는 ESC
                print("Calibration cancelled.")
                break
            if key == ord("r"):
                clicked.clear()
                print("Reset clicked points.")
            if key in (ord("s"), 13, 10) and len(clicked) == 4:  # s 또는 Enter
                matrix = HomographyMapper.compute_and_save(clicked, world_points, output_path)
                mapper = HomographyMapper(output_path)
                errors = []
                for (px, py), (wx, wy) in zip(clicked, world_points):
                    rx, ry = mapper.pixel_to_robot(px, py)
                    errors.append(float(np.hypot(rx - wx, ry - wy)))
                print(f"Saved homography matrix to {output_path}")
                print(matrix)
                print(f"Max reprojection error: {max(errors):.6f} mm")
                break
    finally:
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive 4-point Homography Calibration")
    parser.add_argument("--source", type=int, default=0, help="USB camera index (default: 0)")
    parser.add_argument("--image", type=Path, default=None, help="Optional static image path")
    parser.add_argument("--demo", action="store_true", help="Use synthetic demo calibration image")
    parser.add_argument(
        "--world-points",
        type=str,
        default=None,
        help="4 known robot-frame corners in mm as 'x1,y1;x2,y2;x3,y3;x4,y4'",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("backend/vision/H.npy"),
        help="Output .npy path (default: backend/vision/H.npy)",
    )
    args = parser.parse_args()

    world_pts = (
        parse_world_points(args.world_points)
        if args.world_points
        else DEFAULT_WORLD_CORNERS_MM.copy()
    )
    run_calibration(
        world_points=world_pts,
        output_path=args.output,
        source=args.source,
        image_path=args.image,
        demo=args.demo,
    )


if __name__ == "__main__":
    main()
