#!/usr/bin/env python3
"""Standalone camera check for the QR-recognition component.

This utility intentionally does not drive a robot or publish ROS messages. It
is useful for verifying that a webcam/OAK-D video can decode the expected QR
payloads and for recording an honest component-level demo.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple, Union

import cv2
import numpy as np
from pyzbar.pyzbar import decode

Point = Tuple[int, int]
Color = Tuple[int, int, int]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Check numeric QR codes from a camera or video file."
    )
    parser.add_argument(
        "--source",
        default="0",
        help="Camera index such as 0, or a video-file path.",
    )
    parser.add_argument(
        "--expected",
        nargs="+",
        type=int,
        default=[1, 2, 3, 4],
        help="Expected numeric QR payloads.",
    )
    parser.add_argument(
        "--confirm-frames",
        type=int,
        default=2,
        help="Consecutive visible frames required before confirmation.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Optional annotated output video path, for example demo.mp4.",
    )
    parser.add_argument(
        "--no-window",
        action="store_true",
        help="Do not open an OpenCV preview window.",
    )
    return parser.parse_args()


def parse_source(value: str) -> Union[int, str]:
    stripped = value.strip()
    if stripped.lstrip("-").isdigit():
        return int(stripped)
    return stripped


def polygon_points(polygon) -> List[Point]:
    points = [(int(point.x), int(point.y)) for point in polygon]
    if len(points) > 4:
        hull = cv2.convexHull(np.asarray(points, dtype=np.int32))
        points = [(int(point[0][0]), int(point[0][1])) for point in hull]
    return points


def draw_text(
    image: np.ndarray,
    text: str,
    origin: Point,
    color: Color,
    scale: float = 0.65,
) -> None:
    cv2.putText(
        image,
        text,
        origin,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        (0, 0, 0),
        4,
        cv2.LINE_AA,
    )
    cv2.putText(
        image,
        text,
        origin,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_detection(
    image: np.ndarray,
    points: List[Point],
    label: str,
    color: Color,
) -> None:
    if points:
        polygon = np.asarray(points, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [polygon], True, color, 2)
        x = min(point[0] for point in points)
        y = max(24, min(point[1] for point in points) - 8)
    else:
        x, y = 15, 60
    draw_text(image, label, (x, y), color)


def create_writer(
    output: Optional[Path],
    frame: np.ndarray,
    source_fps: float,
) -> Optional[cv2.VideoWriter]:
    if output is None:
        return None
    output.parent.mkdir(parents=True, exist_ok=True)
    height, width = frame.shape[:2]
    fps = source_fps if math.isfinite(source_fps) and source_fps > 1.0 else 30.0
    writer = cv2.VideoWriter(
        str(output),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"Could not open output video: {output}")
    return writer


def main() -> int:
    args = parse_args()
    expected: Set[int] = set(args.expected)
    if not expected:
        raise ValueError("--expected must contain at least one integer")
    confirm_frames = max(1, int(args.confirm_frames))

    source = parse_source(args.source)
    capture = cv2.VideoCapture(source)
    if not capture.isOpened():
        raise RuntimeError(f"Could not open camera/video source: {args.source}")

    seen: Set[int] = set()
    candidate_counts: Dict[int, int] = {qr_id: 0 for qr_id in expected}
    writer: Optional[cv2.VideoWriter] = None
    source_fps = float(capture.get(cv2.CAP_PROP_FPS))

    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break

            detections = []
            visible: Set[int] = set()
            for obj in decode(frame):
                try:
                    payload = obj.data.decode("utf-8").strip()
                except UnicodeDecodeError:
                    payload = "<decode-error>"
                try:
                    qr_id: Optional[int] = int(payload)
                except ValueError:
                    qr_id = None
                points = polygon_points(obj.polygon)
                detections.append((qr_id, payload, points))
                if qr_id in expected:
                    visible.add(qr_id)

            for qr_id in expected:
                if qr_id in seen:
                    continue
                if qr_id in visible:
                    candidate_counts[qr_id] = min(
                        candidate_counts[qr_id] + 1,
                        confirm_frames,
                    )
                else:
                    candidate_counts[qr_id] = 0

            for qr_id in sorted(visible):
                if qr_id not in seen and candidate_counts[qr_id] >= confirm_frames:
                    seen.add(qr_id)
                    print(
                        f"QR {qr_id} confirmed by camera "
                        f"({len(seen)}/{len(expected)})"
                    )

            for qr_id, payload, points in detections:
                if qr_id in expected:
                    if qr_id in seen:
                        label = f"QR {qr_id} CONFIRMED"
                        color = (0, 255, 0)
                    else:
                        label = (
                            f"QR {qr_id} CAMERA CHECK "
                            f"{candidate_counts[qr_id]}/{confirm_frames}"
                        )
                        color = (0, 220, 255)
                else:
                    label = f"IGNORED: {payload[:24]}"
                    color = (160, 160, 160)
                draw_detection(frame, points, label, color)

            seen_text = ",".join(str(value) for value in sorted(seen)) or "-"
            draw_text(
                frame,
                (
                    f"QR camera {len(seen)}/{len(expected)} "
                    f"| confirmed: {seen_text}"
                ),
                (15, 30),
                (255, 255, 255),
                0.7,
            )
            if seen == expected:
                draw_text(
                    frame,
                    "ALL EXPECTED QR CODES CONFIRMED",
                    (15, 62),
                    (0, 255, 0),
                    0.7,
                )

            if writer is None and args.output is not None:
                writer = create_writer(args.output, frame, source_fps)
            if writer is not None:
                writer.write(frame)

            if not args.no_window:
                cv2.imshow("QR camera component check", frame)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        if not args.no_window:
            cv2.destroyAllWindows()

    print(f"Confirmed IDs: {sorted(seen)}")
    missing = sorted(expected - seen)
    if missing:
        print(f"Missing IDs: {missing}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
