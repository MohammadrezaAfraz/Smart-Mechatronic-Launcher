"""
3-D Object Tracking System  –  با پخش UDP لحظه‌ای (مخصوص توپ تنیس)
===================================================================
مختصات (X, Y, Z) را در هر فریم از طریق UDP به آدرس زیر ارسال می‌کند:

    Host : 127.0.0.1  (localhost)
    Port : 5006       <-- پورت جدید برای جلوگیری از تداخل با جسم قرمز

فرمت پیام ارسالی (رشته متنی):
    "X:12.3,Y:-4.5,Z:87.6,R:88.2,T:5.1,P:-2.9\n"
"""

import cv2
import math
import socket
import numpy as np
from collections import deque


# ══════════════════════════════════════════════
# تنظیمات UDP (تغییر یافته به 5006 برای جلوگیری از تداخل)
# ══════════════════════════════════════════════
UDP_IP   : str = "127.0.0.1"   # آدرس گیرنده (همین دستگاه)
UDP_PORT : int = 5006        # پورت گیرنده جدید


# ══════════════════════════════════════════════
# ثوابت کالیبراسیون مخصوص توپ تنیس
# ══════════════════════════════════════════════
FOCAL_LENGTH  : float = 506.60   # px  (از اسکریپت کالیبراسیون فاصله کانونی)
REAL_DIAMETER : float = 6.80     # cm  (قطر واقعی توپ تنیس)

# جدول کالیبراسیون زوایا (انحراف پیکسل → درجه)
PX_H  : list[float] = [0, 36,  80, 127, 181, 236, 296]
DEG_H : list[float] = [0,  5,  10,  15,  20,  25,  30]

PX_V  : list[float] = [0, 39,  86, 138, 186, 231]
DEG_V : list[float] = [0,  5,  10,  15,  20,  25]


# ══════════════════════════════════════════════
# تنظیمات تشخیص توپ تنیس (بازه زرد-سبز بهینه شده)
# ══════════════════════════════════════════════
LOWER_YELLOW_GREEN = np.array([25,  60,  60])
UPPER_YELLOW_GREEN = np.array([80, 255, 255])

MIN_CONTOUR_AREA   : float = 400.0   # حداقل مساحت کانتور (پیکسل مربع)
SMOOTH_FRAMES      : int   = 5       # تعداد فریم‌ها جهت میانگین‌گیری و حذف پرش


# ══════════════════════════════════════════════
# ثوابت نمایش تصویری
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
# توابع اصلی محاسباتی و ارتباطی
# ══════════════════════════════════════════════

def pixel_to_angle(dx: float, dy: float) -> tuple[float, float]:
    """تبدیل افست پیکسلی مرکز تصویر به زوایای تتا و فی با درونیابی خطی کالیبراسیون"""
    theta_mag = float(np.interp(abs(dx), PX_H, DEG_H))
    phi_mag   = float(np.interp(abs(dy), PX_V, DEG_V))

    theta =  theta_mag if dx > 0 else -theta_mag
    phi   = -phi_mag   if dy > 0 else  phi_mag

    return theta, phi


def weighted_distance(mask: np.ndarray, rect: tuple) -> float:
    """محاسبه دقیق فاصله قطری (R) توپ بر اساس قطر و مدل دوربین پین‌هول"""
    (cx, cy), (w, h), angle = rect

    # تراز کردن ماسک برای خواندن ابعاد دقیق تر
    M            = cv2.getRotationMatrix2D((cx, cy), angle, 1.0)
    aligned_mask = cv2.warpAffine(mask, M, (mask.shape[1], mask.shape[0]))  # noqa: F841

    px_width  = max(float(w), 1.0)
    px_length = max(float(h), 1.0)

    dist_w = (REAL_DIAMETER * FOCAL_LENGTH) / px_width
    dist_l = (REAL_DIAMETER * FOCAL_LENGTH) / px_length

    # میانگین همگن برای توپ کروی شکل
    return (dist_w + dist_l) / 2.0


def spherical_to_cartesian(
    R: float, theta_deg: float, phi_deg: float
) -> tuple[float, float, float]:
    """تبدیل مختصات کروی به دکارتی (X, Y, Z) بر حسب سانتی‌متر"""
    t = math.radians(theta_deg)
    p = math.radians(phi_deg)
    X = R * math.sin(t)
    Y = R * math.sin(p)
    Z = math.sqrt(max(R**2 - X**2 - Y**2, 0.0))
    return X, Y, Z


def is_tennis_ball(contour) -> bool:
    """فیلتر هندسی جهت تایید دایره‌ای بودن جسم و رد کردن اجسام نامنظم"""
    # ۱. بررسی دایره‌ای بودن (Circularity)
    perimeter = cv2.arcLength(contour, True)
    if perimeter == 0:
        return False
    area = cv2.contourArea(contour)
    circularity = (4 * math.pi * area) / (perimeter ** 2)

    # ۲. بررسی نسبت ابعاد عرض به ارتفاع (Aspect Ratio)
    x, y, w, h = cv2.boundingRect(contour)
    aspect_ratio = float(w) / h if h != 0 else 0

    # ۳. بررسی میزان پر بودن سطح کانتور (Solidity)
    hull = cv2.convexHull(contour)
    hull_area = cv2.contourArea(hull)
    solidity = float(area) / hull_area if hull_area != 0 else 0

    # ارزیابی شرایط هندسی توپ تنیس با آستانه بهینه:
    is_round = circularity > 0.60
    is_square_like = 0.70 <= aspect_ratio <= 1.30
    is_solid = solidity > 0.80

    return is_round and is_square_like and is_solid


def send_udp(
    sock:  socket.socket,
    X:     float,
    Y:     float,
    Z:     float,
    R:     float,
    theta: float,
    phi:   float,
) -> None:
    """ارسال اطلاعات مختصات از طریق سوکت UDP"""
    msg = (
        f"X:{X:.3f},Y:{Y:.3f},Z:{Z:.3f},"
        f"R:{R:.3f},T:{theta:.3f},P:{phi:.3f}\n"
    )
    try:
        sock.sendto(msg.encode(), (UDP_IP, UDP_PORT))
    except OSError:
        pass   # نادیده گرفتن خطا در صورت عدم حضور کلاینت فعال


def draw_hud(
    frame: np.ndarray,
    R:     float,
    theta: float,
    phi:   float,
    X:     float,
    Y:     float,
    Z:     float,
) -> None:
    """نمایش زنده مقادیر بر روی کادر تصویر (HUD)"""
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

    # نشانگر ارسال داده UDP
    cv2.putText(frame, f"UDP -> {UDP_IP}:{UDP_PORT}",
                (20, frame.shape[0] - 30), FONT, 0.45, CLR_CYAN, 1)
    cv2.putText(frame, "Press Q to quit",
                (20, frame.shape[0] - 10), FONT, 0.45, CLR_GREY, 1)


# ══════════════════════════════════════════════
# حلقه اصلی سیستم ردیاب
# ══════════════════════════════════════════════

def main() -> None:
    # ساخت سوکت ارسال داده UDP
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
    print("  3-D TENNIS BALL TRACKER  –  running")
    print("=" * 55)
    print(f"  Resolution : {frame_w} × {frame_h} px")
    print(f"  Focal      : {FOCAL_LENGTH} px")
    print(f"  Ball Dia   : {REAL_DIAMETER} cm")
    print(f"  UDP Output : {UDP_IP}:{UDP_PORT}")
    print("  Press Q to quit.\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # ── ۱. پردازش تصویر و ماسک رنگی ─────────────────────────────
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, LOWER_YELLOW_GREEN, UPPER_YELLOW_GREEN)
        
        # حذف نویزهای ریز اطراف کانتور توپ با المان بیضی
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.erode(mask, kernel, iterations=2)
        mask = cv2.dilate(mask, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # ── ۲. فیلتر هندسی کانتورها ──────────────────────────────────
        valid_contours = []
        for c in contours:
            if cv2.contourArea(c) >= MIN_CONTOUR_AREA:
                if is_tennis_ball(c):
                    valid_contours.append(c)

        if valid_contours:
            # انتخاب بزرگترین کانتور هندسی معتبر به عنوان توپ تنیس اصلی
            c = max(valid_contours, key=cv2.contourArea)
            rect = cv2.minAreaRect(c)
            
            # رسم دایره محیطی دور توپ ردیابی شده
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(c)
            cv2.circle(frame, (int(circle_x), int(circle_y)), int(radius), CLR_YELLOW, 2)

            obj_cx = int(circle_x)
            obj_cy = int(circle_y)
            cv2.circle(frame, (obj_cx, obj_cy), 5, CLR_RED, -1)

            # ── ۳. اندازه‌گیری و فیلتر نرم‌کننده (Smoothing) ───────────────
            R_raw              = weighted_distance(mask, rect)
            dx                 = obj_cx - cam_cx
            dy                 = obj_cy - cam_cy
            theta_raw, phi_raw = pixel_to_angle(dx, dy)

            buf_R    .append(R_raw)
            buf_theta.append(theta_raw)
            buf_phi  .append(phi_raw)

            R     = sum(buf_R)     / len(buf_R)
            theta = sum(buf_theta) / len(buf_theta)
            phi   = sum(buf_phi)   / len(buf_phi)

            # ── ۴. تبدیل دکارتی و ارسال بی سیم داده‌ها ────────────────────
            X, Y, Z = spherical_to_cartesian(R, theta, phi)

            # ارسال پیام از طریق پروتکل UDP (روی پورت 5006)
            send_udp(sock, X, Y, Z, R, theta, phi)

            # رسم مقادیر بر روی نمایشگر
            draw_hud(frame, R, theta, phi, X, Y, Z)

        # رسم نشانه مرکزی لنز دوربین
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
