"""
Angular Calibration Script
===========================
Calibrates the camera's pixel-to-degree mapping for both horizontal (X)
and vertical (Y) axes by tracking a red object at known angles.

Usage:
    - Place the red object at the requested angle.
    - Press 'h' to record a horizontal sample.
    - Press 'v' to record a vertical sample.
    - Press 'q' to quit and print calibration results.
"""

import cv2
import numpy as np
from dataclasses import dataclass, field
from typing import Optional


# ──────────────────────────────────────────────
# Configuration
# ──────────────────────────────────────────────
CALIBRATION_ANGLES: list[int] = [5, 10, 15, 20, 25]  # degrees

# Red colour range in HSV colour space
LOWER_RED_1 = np.array([0,   120,  70])
UPPER_RED_1 = np.array([10,  255, 255])
LOWER_RED_2 = np.array([170, 120,  70])
UPPER_RED_2 = np.array([180, 255, 255])

MIN_CONTOUR_AREA = 100   # px²  – discard noise below this area
FONT               = cv2.FONT_HERSHEY_SIMPLEX


# ──────────────────────────────────────────────
# Data container
# ──────────────────────────────────────────────
@dataclass
class CalibrationData:
    horizontal: dict[int, int] = field(default_factory=dict)  # {angle: delta_x}
    vertical:   dict[int, int] = field(default_factory=dict)  # {angle: delta_y}


# ──────────────────────────────────────────────
# Helper – detect the largest red object
# ──────────────────────────────────────────────
def detect_red_object(
    frame: np.ndarray,
) -> Optional[tuple[int, int, int, int]]:
    """
    Detect the largest red object in *frame*.

    Returns
    -------
    (cx, cy, delta_x, delta_y) relative to the frame centre,
    or None if no suitable contour is found.
    """
    h, w = frame.shape[:2]
    center_x, center_y = w // 2, h // 2

    hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = (cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1) |
            cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2))
    mask = cv2.erode (mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < MIN_CONTOUR_AREA:
        return None

    M = cv2.moments(largest)
    if M["m00"] == 0:
        return None

    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])
    return cx, cy, abs(cx - center_x), abs(center_y - cy)


# ──────────────────────────────────────────────
# Helper – draw overlay on frame
# ──────────────────────────────────────────────
def draw_overlay(
    frame:   np.ndarray,
    h_idx:   int,
    v_idx:   int,
    angles:  list[int],
    result:  Optional[tuple[int, int, int, int]],
) -> None:
    h, w = frame.shape[:2]
    cx_f, cy_f = w // 2, h // 2

    # Centre crosshair
    cv2.line(frame, (cx_f, 0),  (cx_f, h),  (0, 255, 255), 1)
    cv2.line(frame, (0, cy_f),  (w, cy_f),  (0, 255, 255), 1)

    # Next-angle prompts
    h_text = (f"Next Horizontal: {angles[h_idx]} deg  [Press H]"
              if h_idx < len(angles) else "Horizontal: DONE")
    v_text = (f"Next Vertical:   {angles[v_idx]} deg  [Press V]"
              if v_idx < len(angles) else "Vertical: DONE")

    h_color = (0, 255, 0) if h_idx < len(angles) else (0, 255, 255)
    v_color = (0, 255, 0) if v_idx < len(angles) else (0, 255, 255)

    cv2.putText(frame, h_text, (10, 30),  FONT, 0.6, h_color, 2)
    cv2.putText(frame, v_text, (10, 60),  FONT, 0.6, v_color, 2)

    if result:
        cx, cy, dx, dy = result
        cv2.circle(frame, (cx, cy), 6, (0, 255, 0), -1)
        cv2.line  (frame, (cx_f, cy_f), (cx, cy), (255, 0, 0), 2)
        cv2.putText(frame, f"dx: {dx} px | dy: {dy} px",
                    (10, h - 20), FONT, 0.7, (255, 255, 255), 2)


# ──────────────────────────────────────────────
# Helper – print calibration report
# ──────────────────────────────────────────────
def print_report(data: CalibrationData, angles: list[int]) -> None:
    print("\n" + "=" * 50)
    print("  CALIBRATION RESULTS  (pixels per degree)")
    print("=" * 50)

    for axis_name, axis_data in [("Horizontal (X-axis)", data.horizontal),
                                  ("Vertical   (Y-axis)", data.vertical)]:
        print(f"\n--- {axis_name} ---")
        print(f"{'Angle':>8}  {'Pixels':>8}  {'Coeff (px/deg)':>16}")
        print("-" * 36)
        for ang in angles:
            if ang in axis_data:
                px   = axis_data[ang]
                coef = px / ang
                print(f"{ang:>6} deg  {px:>6} px  {coef:>14.2f}")


# ──────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────
def main() -> None:
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Cannot open camera.")

    data  = CalibrationData()
    h_idx = v_idx = 0

    print("=" * 55)
    print("  CAMERA ANGULAR CALIBRATION")
    print("=" * 55)
    print(f"Angles to calibrate: {CALIBRATION_ANGLES} degrees")
    print("  H  – record horizontal sample at the displayed angle")
    print("  V  – record vertical   sample at the displayed angle")
    print("  Q  – quit and print results\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        frame  = cv2.flip(frame, 1)
        result = detect_red_object(frame)
        draw_overlay(frame, h_idx, v_idx, CALIBRATION_ANGLES, result)
        cv2.imshow("Angular Calibration", frame)

        key = cv2.waitKey(1) & 0xFF

        if key == ord('h') and result and h_idx < len(CALIBRATION_ANGLES):
            ang = CALIBRATION_ANGLES[h_idx]
            data.horizontal[ang] = result[2]          # delta_x
            print(f"[HORIZONTAL] Recorded: {ang} deg -> {result[2]} px")
            h_idx += 1

        elif key == ord('v') and result and v_idx < len(CALIBRATION_ANGLES):
            ang = CALIBRATION_ANGLES[v_idx]
            data.vertical[ang] = result[3]            # delta_y
            print(f"[VERTICAL]   Recorded: {ang} deg -> {result[3]} px")
            v_idx += 1

        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
    print_report(data, CALIBRATION_ANGLES)


if __name__ == "__main__":
    main()
