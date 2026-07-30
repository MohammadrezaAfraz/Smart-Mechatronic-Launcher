"""
Focal Length Calibration Script
=================================
Estimates the camera's focal length by observing a red object of known
physical dimensions at a fixed, known distance.

Usage:
    - Set REAL_SMALL_CM, REAL_LARGE_CM, and KNOWN_DISTANCE_CM below.
    - Place the red object exactly KNOWN_DISTANCE_CM away from the camera.
    - Press SPACE to record a focal-length sample (take ≥ 5 samples).
    - Press 'q' to quit and print the averaged focal length.
"""

import cv2
import numpy as np
from statistics import mean, stdev


# ──────────────────────────────────────────────
# Configuration  ← edit these values
# ──────────────────────────────────────────────
REAL_SMALL_CM:    float = 6.0    # smaller physical dimension of the object (cm)
REAL_LARGE_CM:    float = 15.8   # larger  physical dimension of the object (cm)
KNOWN_DISTANCE_CM: float = 82.0  # calibration distance from camera to object (cm)

# Red colour range in HSV colour space
LOWER_RED_1 = np.array([0,   120,  70])
UPPER_RED_1 = np.array([10,  255, 255])
LOWER_RED_2 = np.array([170, 120,  70])
UPPER_RED_2 = np.array([180, 255, 255])

MIN_CONTOUR_AREA = 500   # px² – discard noise below this area
FONT               = cv2.FONT_HERSHEY_SIMPLEX


# ──────────────────────────────────────────────
# Helper – detect red object and measure pixel dims
# ──────────────────────────────────────────────
def detect_object(
    frame: np.ndarray,
) -> tuple[bool, float, float, tuple[int, int] | None, object]:
    """
    Detect the largest red object and return its pixel dimensions.

    Returns
    -------
    (found, px_small, px_large, center, contour)
    """
    hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = (cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1) |
            cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2))
    mask = cv2.erode (mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False, 0.0, 0.0, None, None

    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < MIN_CONTOUR_AREA:
        return False, 0.0, 0.0, None, None

    rect   = cv2.minAreaRect(c)
    w, h   = rect[1]
    center = (int(rect[0][0]), int(rect[0][1]))

    px_small = min(w, h)
    px_large = max(w, h)
    return True, px_small, px_large, center, c


# ──────────────────────────────────────────────
# Helper – compute focal length from one reading
# ──────────────────────────────────────────────
def compute_focal(px_small: float, px_large: float) -> float:
    focal_w = (px_small * KNOWN_DISTANCE_CM) / REAL_SMALL_CM
    focal_h = (px_large * KNOWN_DISTANCE_CM) / REAL_LARGE_CM
    return (focal_w + focal_h) / 2.0


# ──────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────
def main() -> None:
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Cannot open camera.")

    recorded: list[float] = []

    print("=" * 55)
    print("  FOCAL LENGTH CALIBRATION")
    print("=" * 55)
    print(f"Object size  : {REAL_SMALL_CM} cm × {REAL_LARGE_CM} cm")
    print(f"Distance     : {KNOWN_DISTANCE_CM} cm")
    print("  SPACE – record sample")
    print("  Q     – quit and show results\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        found, px_small, px_large, center, c = detect_object(frame)

        if found and center is not None:
            # Draw bounding box
            rect = cv2.minAreaRect(c)
            box  = np.int32(cv2.boxPoints(rect))
            cv2.drawContours(frame, [box], 0, (0, 255, 255), 2)
            cv2.circle(frame, center, 5, (0, 0, 255), -1)
            cv2.drawMarker(frame, center, (255, 0, 0), cv2.MARKER_CROSS, 20, 2)

            # Live focal length estimate
            focal_live = compute_focal(px_small, px_large)

            cv2.putText(frame, f"W (px): {int(px_small)}",      (20,  40), FONT, 0.7, (255, 255, 0), 2)
            cv2.putText(frame, f"H (px): {int(px_large)}",      (20,  70), FONT, 0.7, (255, 255, 0), 2)
            cv2.putText(frame, f"Est. Focal: {focal_live:.1f}", (20, 100), FONT, 0.7, (0, 255, 0),   2)

        sample_count_text = f"Samples: {len(recorded)}"
        cv2.putText(frame, sample_count_text, (20, 140), FONT, 0.7, (200, 200, 200), 2)
        cv2.putText(frame, "SPACE = record | Q = quit",
                    (20, frame.shape[0] - 15), FONT, 0.5, (180, 180, 180), 1)
        cv2.imshow("Focal Length Calibration  –  Press SPACE to record", frame)

        key = cv2.waitKey(1) & 0xFF

        # Record sample
        if key == 32 and found and center is not None:
            focal = compute_focal(px_small, px_large)
            recorded.append(focal)
            print(f"[RECORDED #{len(recorded):>2}]  "
                  f"W={int(px_small)} px  H={int(px_large)} px  "
                  f"→  focal = {focal:.2f}")

            # Flash green feedback
            cv2.circle(frame, center, 20, (0, 255, 0), -1)
            cv2.imshow("Focal Length Calibration  –  Press SPACE to record", frame)
            cv2.waitKey(120)

        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    # ── Final report ──────────────────────────
    print("\n" + "=" * 50)
    if recorded:
        final_focal = mean(recorded)
        print(f"  Samples recorded  : {len(recorded)}")
        print(f"  Mean focal length : {final_focal:.2f} px")
        if len(recorded) > 1:
            print(f"  Std deviation     : {stdev(recorded):.2f} px")
        print(f"\n  >>>  Use FOCAL_LENGTH = {final_focal:.2f}  in the tracking script")
    else:
        print("  No samples were recorded.")
    print("=" * 50)


if __name__ == "__main__":
    main()
