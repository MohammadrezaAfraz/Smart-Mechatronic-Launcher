"""
3-D Object Tracking System  –  با پخش UDP لحظه‌ای
====================================================
علاوه بر نمایش تصویری، مختصات (X, Y, Z) را هر فریم از طریق UDP
به آدرس زیر ارسال می‌کند:

    Host : 127.0.0.1  (localhost)
    Port : 5005

فرمت پیام ارسالی (رشته متنی):
    "X:12.3,Y:-4.5,Z:87.6,R:88.2,T:5.1,P:-2.9\n"

دریافت در پایتون:
    → فایل  receiver_python.py

دریافت در متلب:
    → فایل  receiver_matlab.m
"""

import cv2
import math
import socket
import numpy as np
from collections import deque


# ══════════════════════════════════════════════
# تنظیمات UDP
# ══════════════════════════════════════════════
UDP_IP   : str = "127.0.0.1"   # آدرس گیرنده  (همین دستگاه)
UDP_PORT : int = 5005           # پورت گیرنده
# برای ارسال به دستگاه دیگر، آدرس IP آن را اینجا بنویسید
# مثال: UDP_IP = "192.168.1.50"


# ══════════════════════════════════════════════
# ثوابت کالیبراسیون
# ══════════════════════════════════════════════
FOCAL_LENGTH : float = 506.60
REAL_WIDTH   : float = 6.0
REAL_LENGTH  : float = 15.8

PX_H  : list[float] = [0, 36,  80, 127, 181, 236, 296]
DEG_H : list[float] = [0,  5,  10,  15,  20,  25,  30]

PX_V  : list[float] = [0, 39,  86, 138, 186, 231]
DEG_V : list[float] = [0,  5,  10,  15,  20,  25]


# ══════════════════════════════════════════════
# تنظیمات تشخیص
# ══════════════════════════════════════════════
LOWER_RED_1 = np.array([0,   120,  70])
UPPER_RED_1 = np.array([10,  255, 255])
LOWER_RED_2 = np.array([170, 120,  70])
UPPER_RED_2 = np.array([180, 255, 255])

MIN_CONTOUR_AREA : float = 500.0
SMOOTH_FRAMES    : int   = 5


# ══════════════════════════════════════════════
# ثوابت نمایش
# ══════════════════════════════════════════════
FONT       = cv2.FONT_HERSHEY_SIMPLEX
CLR_GREEN  = (0,   255,   0)
CLR_YELLOW = (0,   255, 255)
CLR_ORANGE = (0,   165, 255)
CLR_BLUE   = (255,   0,   0)
CLR_RED    = (0,     0, 255)
CLR_WHITE  = (255, 255, 255)
CLR_GREY   = (180, 180, 180)
CLR_CYAN   = (255, 255,   0)


# ══════════════════════════════════════════════
# بافرهای smoothing
# ══════════════════════════════════════════════
buf_R     : deque[float] = deque(maxlen=SMOOTH_FRAMES)
buf_theta : deque[float] = deque(maxlen=SMOOTH_FRAMES)
buf_phi   : deque[float] = deque(maxlen=SMOOTH_FRAMES)


# ══════════════════════════════════════════════
# توابع اصلی
# ══════════════════════════════════════════════

def pixel_to_angle(dx: float, dy: float) -> tuple[float, float]:
    theta_mag = float(np.interp(abs(dx), PX_H, DEG_H))
    phi_mag   = float(np.interp(abs(dy), PX_V, DEG_V))
    theta =  theta_mag if dx > 0 else -theta_mag
    phi   = -phi_mag   if dy > 0 else  phi_mag
    return theta, phi


def weighted_distance(mask: np.ndarray, rect: tuple) -> float:
    (cx, cy), (w, h), angle = rect
    M            = cv2.getRotationMatrix2D((cx, cy), angle, 1.0)
    aligned_mask = cv2.warpAffine(mask, M, (mask.shape[1], mask.shape[0]))  # noqa: F841
    px_width  = max(float(min(w, h)), 1.0)
    px_length = max(float(max(w, h)), 1.0)
    dist_w = (REAL_WIDTH  * FOCAL_LENGTH) / px_width
    dist_l = (REAL_LENGTH * FOCAL_LENGTH) / px_length
    return (dist_w * 2.0 + dist_l * 3.0) / 5.0


def spherical_to_cartesian(
    R: float, theta_deg: float, phi_deg: float
) -> tuple[float, float, float]:
    t = math.radians(theta_deg)
    p = math.radians(phi_deg)
    X = R * math.sin(t)
    Y = R * math.sin(p)
    Z = math.sqrt(max(R**2 - X**2 - Y**2, 0.0))
    return X, Y, Z


def send_udp(
    sock:  socket.socket,
    X:     float,
    Y:     float,
    Z:     float,
    R:     float,
    theta: float,
    phi:   float,
) -> None:
    """
    مختصات را با فرمت CSV-like از طریق UDP ارسال می‌کند.
    فرمت:  X:val,Y:val,Z:val,R:val,T:val,P:val\n
    """
    msg = (
        f"X:{X:.3f},Y:{Y:.3f},Z:{Z:.3f},"
        f"R:{R:.3f},T:{theta:.3f},P:{phi:.3f}\n"
    )
    try:
        sock.sendto(msg.encode(), (UDP_IP, UDP_PORT))
    except OSError:
        pass   # اگر گیرنده‌ای وصل نباشد، خطا نادیده گرفته می‌شود


def draw_hud(
    frame: np.ndarray,
    R:     float,
    theta: float,
    phi:   float,
    X:     float,
    Y:     float,
    Z:     float,
) -> None:
    """HUD را روی فریم رسم می‌کند."""
    lines = [
        (f"R     : {R:.1f} cm",      CLR_GREEN,  30),
        (f"Theta : {theta:.1f} deg", CLR_YELLOW, 60),
        (f"Phi   : {phi:.1f} deg",   CLR_YELLOW, 90),
        (f"X     : {X:.1f} cm",      CLR_ORANGE, 130),
        (f"Y     : {Y:.1f} cm",      CLR_ORANGE, 160),
        (f"Z     : {Z:.1f} cm",      CLR_ORANGE, 190),
    ]
    for text, colour, y in lines:
        cv2.putText(frame, text, (20, y), FONT, 0.6, colour, 2)

    # نشانگر ارسال UDP
    cv2.putText(frame, f"UDP → {UDP_IP}:{UDP_PORT}",
                (20, frame.shape[0] - 30), FONT, 0.45, CLR_CYAN, 1)
    cv2.putText(frame, "Press Q to quit",
                (20, frame.shape[0] - 10), FONT, 0.45, CLR_GREY, 1)


# ══════════════════════════════════════════════
# حلقه اصلی
# ══════════════════════════════════════════════

def main() -> None:
    # ساخت سوکت UDP (بدون bind – فقط ارسال)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Cannot open camera.")

    ret, init_frame = cap.read()
    if not ret:
        raise RuntimeError("Cannot read from camera.")

    frame_h, frame_w = init_frame.shape[:2]
    cam_cx, cam_cy   = frame_w // 2, frame_h // 2

    print("=" * 55)
    print("  3-D TRACKING SYSTEM  –  running")
    print("=" * 55)
    print(f"  Resolution : {frame_w} × {frame_h} px")
    print(f"  Focal      : {FOCAL_LENGTH} px")
    print(f"  Object     : {REAL_WIDTH} cm × {REAL_LENGTH} cm")
    print(f"  UDP output : {UDP_IP}:{UDP_PORT}")
    print(f"  Format     : X:val,Y:val,Z:val,R:val,T:val,P:val")
    print("  Press Q to quit.\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # ── تشخیص ────────────────────────────────────────────────────
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = (cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1) |
                cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2))
        mask = cv2.erode (mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            c = max(contours, key=cv2.contourArea)

            if cv2.contourArea(c) >= MIN_CONTOUR_AREA:
                rect = cv2.minAreaRect(c)
                box  = np.int32(cv2.boxPoints(rect))
                cv2.drawContours(frame, [box], 0, CLR_YELLOW, 2)

                obj_cx = int(rect[0][0])
                obj_cy = int(rect[0][1])
                cv2.circle(frame, (obj_cx, obj_cy), 5, CLR_RED, -1)

                # ── اندازه‌گیری ───────────────────────────────────────
                R_raw              = weighted_distance(mask, rect)
                dx                 = obj_cx - cam_cx
                dy                 = obj_cy - cam_cy
                theta_raw, phi_raw = pixel_to_angle(dx, dy)

                # ── smoothing ─────────────────────────────────────────
                buf_R    .append(R_raw)
                buf_theta.append(theta_raw)
                buf_phi  .append(phi_raw)

                R     = sum(buf_R)     / len(buf_R)
                theta = sum(buf_theta) / len(buf_theta)
                phi   = sum(buf_phi)   / len(buf_phi)

                # ── تبدیل مختصات ──────────────────────────────────────
                X, Y, Z = spherical_to_cartesian(R, theta, phi)

                # ── ارسال UDP  ◄ خط جدید ──────────────────────────────
                send_udp(sock, X, Y, Z, R, theta, phi)

                # ── HUD ───────────────────────────────────────────────
                draw_hud(frame, R, theta, phi, X, Y, Z)

        cv2.drawMarker(frame, (cam_cx, cam_cy), CLR_BLUE,
                       cv2.MARKER_CROSS, 20, 1)
        cv2.imshow("3-D Tracking System", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
    sock.close()
    print("Tracking stopped.")


if __name__ == "__main__":
    main()
