# OpenMV v5 固件（csi 模块）— 白色底板 + 银白色反光钢珠追踪
# 串口帧格式：<水平命令><垂直命令>'\n'，9600 8N1
# 核心：灰度阈值 + 色块 + ROI/形状过滤；Hough 作为备选

import csi
import time
import image
from machine import UART

# ===== 现场调参区 =====
USE_HOUGH = False         # 先试 False=灰度色块（快，对小球更敏感）；球是亮白的再改 True
R_MIN = 2                 # 钢珠最小半径(px)；小球要往下调
R_MAX = 50                # 最大半径(px)
CIRCLE_THRESHOLD = 1500   # Hough 模式：漏检调小，误检调大
GRAY_MAX = 75             # 色块模式：取"背景中位数 - 40"左右（当前背景≈100）
MIN_PIXELS = 15           # 色块模式最小像素数
MIN_FILL = 0.55           # 色块填充率下限：球≈0.7~0.8，纸边碎块通常更低
SEARCH_ROI = (10, 10, 220, 250)   # A4 纸内部区域，排除纸边/暗环境；按画面微调

DEAD_X = 20
DEAD_Y = 15
FAST_X = 35
FAST_Y = 30
DEBUG_ONLY_DELTA = False
DEBUG_BINARY = False       # 调试：True 时帧缓冲显示二值图（白=当前阈值认为的目标）

LOST_TOLERANCE = 5        # 连续丢帧超过它才放弃上次位置（防纸边抢目标）
MAX_JUMP = 70             # 一帧内球允许跳动的最大像素；超出视为纸边/背景误抓

uart = UART(3, 9600, timeout=10)   # H7：UART3 = P4(TX)/P5(RX)

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.GRAYSCALE)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)      # v5 的 skip_frames：等自动曝光/增益/白平衡收敛
csi0.auto_gain(False)         # 关闭即锁定当前增益
csi0.auto_whitebal(False)
csi0.auto_exposure(False)     # 关闭即锁定当前曝光
# 如需跨上电严格可复现：先 print(csi0.exposure_us(), csi0.gain_db()) 读出数值，再写死：
# csi0.auto_gain(False, gain_db=6)
# csi0.auto_exposure(False, exposure_us=12000)

clock = time.clock()
last_cx = None
last_cy = None
lost_cnt = 0


def field(obj, name):
    """v5 返回 attrtuple（属性），4.x 是方法；读不到返回 None。"""
    v = getattr(obj, name, None)
    if v is None:
        return None
    return v() if callable(v) else v


def find_ball(img):
    global last_cx, last_cy
    W, H = img.width(), img.height()

    full = SEARCH_ROI if SEARCH_ROI is not None else (0, 0, W, H)

    rois = []
    if last_cx is not None:
        rw, rh = W // 2, H // 2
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
                    continue          # 读不到就跳过，绝不返回 0 坐标
                if best is None:
                    best = (x, y, r, m)
                elif last_cx is not None:
                    # 有历史位置时优先离上一帧最近的圆，防止屏幕等强边缘抢走目标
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
                if abs(w - h) > max(3, w // 3):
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
                        continue          # 离上一帧太远：纸边/背景，不要
                    rank = pixels / (1.0 + d2 / 400.0)
                else:
                    # 初次锁定：靠近画面中心的块优先，避免一上电锁到纸边/背景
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
    img = csi0.snapshot().scale(hint=image.ROTATE_270)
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
            print('delta:', int(delta_x), int(delta_y), 'ball: None')
    if frame_cnt % 30 == 0:
        print('fps:', clock.fps(), 'send:', send1, send2)

    if DEBUG_BINARY:
        img.binary([(0, GRAY_MAX)])