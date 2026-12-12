
import csi
import time
import image
from machine import UART

USE_HOUGH = False
R_MIN = 2                 # 钢珠最小半径(px)
R_MAX = 40                # 最大半径(px)
CIRCLE_THRESHOLD = 1500   # Hough 模式
GRAY_MAX = 75             # 色块模式
MIN_PIXELS = 18           # 色块模式最小像素数
MIN_FILL = 0.55           # 色块填充率下限
SEARCH_ROI = (10, 10, 220, 250)

DEAD_X = 20
DEAD_Y = 15
FAST_X = 35
FAST_Y = 30
DEBUG_ONLY_DELTA = False
DEBUG_BINARY = False

LOST_TOLERANCE = 5
MAX_JUMP = 110

uart = UART(3, 9600, timeout=10)

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.GRAYSCALE)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)
csi0.auto_gain(False)         # 关闭即锁定当前增益
csi0.auto_whitebal(False)
csi0.auto_exposure(False)     # 关闭即锁定当前曝光

clock = time.clock()
last_cx = None
last_cy = None
lost_cnt = 0
last_blob_count = 0


def field(obj, name):
    v = getattr(obj, name, None)
    if v is None:
        return None
    return v() if callable(v) else v


def find_ball(img):
    global last_cx, last_cy, last_blob_count
    W, H = img.width(), img.height()

    full = SEARCH_ROI if SEARCH_ROI is not None else (0, 0, W, H)

    rois = []
    if last_cx is not None:
        rw, rh = 150, 200
        rx = int(max(0, min(W - rw, last_cx - rw / 2)))
        ry = int(max(0, min(H - rh, last_cy - rh / 2)))
        rois.append((rx, ry, rw, rh))
    rois.append(full)

    for roi in rois:
        if USE_HOUGH:
            circles = img.find_circles(
                roi=roi, threshold=CIRCLE_THRESHOLD,
                x_stride=2, y_stride=2,
                x_margin=8, y_margin=8, r_margin=8,
                r_min=R_MIN, r_max=R_MAX, r_step=2)
            best = None
            for c in circles:
                x = field(c, 'x')
                y = field(c, 'y')
                r = field(c, 'r')
                m = field(c, 'magnitude') or 0
                if x is None or y is None or r is None:
                    continue
                if best is None:
                    best = (x, y, r, m)
                elif last_cx is not None:
                    d_new = (x - last_cx) ** 2 + (y - last_cy) ** 2
                    d_old = (best[0] - last_cx) ** 2 + (best[1] - last_cy) ** 2
                    if d_new < d_old:
                        best = (x, y, r, m)
                elif m > best[3]:
                    best = (x, y, r, m)
            if best is not None:
                return best
        else:
            blobs = img.find_blobs(
                [(0, GRAY_MAX)], roi=roi,
                pixels_threshold=MIN_PIXELS,
                area_threshold=MIN_PIXELS, merge=True)
            last_blob_count = len(blobs)
            best_rect = None
            best_rank = -1.0
            best_score = 0
            for b in blobs:
                rect = field(b, 'rect')
                pixels = field(b, 'pixels')
                if rect is None or pixels is None:
                    continue
                x, y, w, h = rect
                if not (2 * R_MIN <= w <= 2 * R_MAX):
                    continue
                if abs(w - h) > max(4, w // 2):
                    continue
                if pixels < MIN_FILL * w * h:
                    continue

                cx = x + w / 2
                cy = y + h / 2
                if last_cx is not None:
                    dx = cx - last_cx
                    dy = cy - last_cy
                    d2 = dx * dx + dy * dy
                    if d2 > MAX_JUMP * MAX_JUMP:
                        continue
                    rank = pixels / (1.0 + d2 / 400.0)
                else:
                    dx = cx - W / 2
                    dy = cy - H / 2
                    d2 = dx * dx + dy * dy
                    rank = pixels / (1.0 + d2 / 900.0)

                if rank > best_rank:
                    best_rect = rect
                    best_rank = rank
                    best_score = pixels
            if best_rect is not None:
                x, y, w, h = best_rect
                return x + w / 2, y + h / 2, w / 2, best_score

    return None


def send_cmd(h, v):
    uart.write(bytes([ord(h), ord(v), 10]))


frame_cnt = 0

while True:
    clock.tick()
    img = csi0.snapshot().scale(hint=image.ROTATE_90)
    img_center_x = img.width() // 2
    img_center_y = img.height() // 2

    send1 = 'o'
    send2 = 'o'
    delta_x = 0
    delta_y = 0
    found = find_ball(img)

    if found is not None:
        bx, by, br, bm = found
        last_cx, last_cy = bx, by
        lost_cnt = 0
        delta_x = bx - img_center_x
        delta_y = by - img_center_y

        # 水平：a=快右 b=慢右 c=快左 d=慢左 o=不动
        if abs(delta_x) <= DEAD_X:
            send1 = 'o'
        elif delta_x > FAST_X:
            send1 = 'a'
        elif delta_x > 0:
            send1 = 'b'
        elif delta_x < -FAST_X:
            send1 = 'c'
        else:
            send1 = 'd'

        # 垂直：x=快下 z=慢下 y=快上 w=慢上
        if abs(delta_y) <= DEAD_Y:
            send2 = 'o'
        elif delta_y > FAST_Y:
            send2 = 'x'
        elif delta_y > 0:
            send2 = 'z'
        elif delta_y < -FAST_Y:
            send2 = 'y'
        else:
            send2 = 'w'

        img.draw_circle((int(bx), int(by), int(br)), color=255)
        img.draw_cross((int(bx), int(by)), color=255)
    else:
        lost_cnt += 1
        if lost_cnt == 1 and last_cx is not None:
            print('LOST near', int(last_cx), int(last_cy))
        if lost_cnt > LOST_TOLERANCE:
            last_cx = None
            last_cy = None

    if not DEBUG_ONLY_DELTA:
        send_cmd(send1, send2)

    frame_cnt += 1
    if frame_cnt % 10 == 0:
        if found is not None:
            fx, fy, fr, fs = found
            print('delta:', int(delta_x), int(delta_y),
                  'ball:', (int(fx), int(fy), int(fr)), 'score:', int(fs))
        else:
            print('delta:', int(delta_x), int(delta_y),
                  'ball: None blobs:', last_blob_count)
    if frame_cnt % 30 == 0:
        print('fps:', clock.fps(), 'send:', send1, send2)

    if DEBUG_BINARY:
        img.binary([(0, GRAY_MAX)])
