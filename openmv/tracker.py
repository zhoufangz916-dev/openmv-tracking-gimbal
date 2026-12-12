
import csi
import image
import ml
import os
import time
from machine import UART

USE_HOUGH = False
R_MIN = 2
R_MAX = 24                # 球半径上限
CIRCLE_THRESHOLD = 1500
GRAY_MAX = 75
MIN_PIXELS = 18
MIN_FILL = 0.55
SEARCH_ROI = (2, 2, 236, 316)   # 接近全画面

DEAD_X = 25               # 死区
DEAD_Y = 20
FAST_X = 30               # 快档
FAST_Y = 26
DEBUG_ONLY_DELTA = False
FLIP_H = False            # 水平方向反向（左右对调）：当前实测不需要
FLIP_V = True             # 垂直方向反向（上下对调）：摄像头 180° 后需要

LOST_TOLERANCE = 10
HOLD_ON_LOSS = 8
MAX_JUMP = 110

# ===== AI 参数 =====
AI_ON = True
AI_CONFIRM = 0.60
AI_RETRY_COOLDOWN = 15
AI_NEW_TARGET_JUMP = 60
AI_MODEL_PATH = "/sdcard/trained.tflite"

# ===== 曝光参数 =====
EXPOSURE_SCALE = 0.40
# 想固定曝光就直接填微秒数（例如 8000）；None 表示启动时自动扫描增益/曝光
MANUAL_EXPOSURE_US = 21450
# 固定增益（dB）
MANUAL_GAIN_DB = 20.0
# 根据启动时纸面亮度自动设置 GRAY_MAX
AUTO_GRAY_MAX = False
# 启动校准时希望纸面达到的中位灰度
TARGET_MEDIAN = 105

uart = UART(3, 9600, timeout=10)

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.GRAYSCALE)
csi0.framesize(csi.QVGA)

try:
    csi0.auto_exposure(True)
    csi0.auto_gain(True)
    csi0.auto_whitebal(True)
except Exception as e:
    print("enable auto failed:", e)

csi0.snapshot(time=2000)      # 自动曝光/增益收敛
csi0.auto_whitebal(False)

def _median(img, roi=None):
    try:
        if roi is None:
            st = img.get_statistics()
        else:
            st = img.get_statistics(roi=roi)
        m = getattr(st, 'median', None)
        return m() if callable(m) else m
    except Exception:
        return None


def _center_roi(img):
    W, H = img.width(), img.height()
    return (max(0, W // 2 - 60), max(0, H // 2 - 60), 120, 120)


med = None
if MANUAL_EXPOSURE_US is not None:
    if MANUAL_GAIN_DB is not None:
        csi0.auto_gain(False, gain_db=MANUAL_GAIN_DB)
    else:
        csi0.auto_gain(False)
    csi0.auto_exposure(False, exposure_us=MANUAL_EXPOSURE_US)
    for _ in range(10):
        csi0.snapshot()
    img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
    med = _median(img0, _center_roi(img0))
    print("manual exp:", MANUAL_EXPOSURE_US, "gain:", MANUAL_GAIN_DB,
          "center median:", med)
else:
    best = None          # (diff, gain, exp, med)
    found = False
    for g in (10, 15, 20, 25, 30):
        try:
            csi0.auto_gain(False, gain_db=g)
        except Exception as e:
            print("set gain failed:", e)
            break
        for e in (8000, 12000, 16000, 20000, 21450):
            try:
                csi0.auto_exposure(False, exposure_us=e)
            except Exception as ex:
                print("set exp failed:", ex)
                break
            for _ in range(5):
                csi0.snapshot()
            img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
            m = _median(img0, _center_roi(img0))
            if m is None:
                continue
            d = abs(m - TARGET_MEDIAN)
            if best is None or d < best[0]:
                best = (d, g, e, m)
            if TARGET_MEDIAN - 25 <= m <= TARGET_MEDIAN + 25:
                found = True
                break
        if found:
            break

    if best is not None:
        d, g, e, m = best
        csi0.auto_gain(False, gain_db=g)
        csi0.auto_exposure(False, exposure_us=e)
        for _ in range(10):
            csi0.snapshot()
        img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
        med = _median(img0, _center_roi(img0))
        print("calib gain:", g, "exp:", e, "center median:", med)

        if med is not None and med < 60:
            csi0.auto_gain(False, gain_db=30)
            csi0.auto_exposure(False, exposure_us=21450)
            for _ in range(10):
                csi0.snapshot()
            img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
            med = _median(img0, _center_roi(img0))
            print("fallback gain 30 exp 21450 median:", med)
            if med is not None and med < 60:
                print("WARNING: scene still dark, increase lighting")
    else:
        try:
            csi0.auto_exposure(True)
            csi0.auto_gain(True)
        except Exception:
            pass
        img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
        med = _median(img0, _center_roi(img0))
        print("calib failed, auto median:", med)

if AUTO_GRAY_MAX and med is not None:
    GRAY_MAX = max(25, min(75, int(med * 0.65)))
    print("GRAY_MAX set to", GRAY_MAX)

ai_ready = False
ball_idx = 0
try:
    model = ml.Model(AI_MODEL_PATH, load_to_fb=True)
    labels = model.labels
    norm = ml.Normalization(scale=(-1.0, 1.0))
    for i, name in enumerate(labels):
        if name == "ball":
            ball_idx = i
    ai_ready = True
    print("AI model loaded, labels:", labels)
except Exception as e:
    print("AI load failed, blob only:", e)

clock = time.clock()
last_cx = None
last_cy = None
last_r = None             # 上次锁定球的半径，用于候选尺寸一致性过滤
last_send1 = 'o'
last_send2 = 'o'
lost_cnt = 0
last_blob_count = 0
confirmed = False


def field(obj, name):
    v = getattr(obj, name, None)
    if v is None:
        return None
    return v() if callable(v) else v


def find_ball(img):
    global last_cx, last_cy, last_blob_count, last_r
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
            stride = 2 if last_cx is None else 1
            blobs = img.find_blobs(
                [(0, GRAY_MAX)], roi=roi,
                pixels_threshold=MIN_PIXELS,
                area_threshold=MIN_PIXELS, merge=True, margin=3,
                x_stride=stride, y_stride=stride)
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
                fill = pixels / float(w * h)
                if stride > 1:
                    fill = min(1.0, fill * stride * stride)
                if fill < MIN_FILL:
                    continue
                if last_r is not None:
                    r_est = min(w, h) / 2.0
                    if not (0.5 * last_r <= r_est <= 2.0 * last_r):
                        continue

                cx = x + w / 2
                cy = y + h / 2
                if last_cx is not None:
                    d2 = (cx - last_cx) ** 2 + (cy - last_cy) ** 2
                    if d2 > MAX_JUMP * MAX_JUMP:
                        continue
                    rank = pixels / (1.0 + d2 / 400.0)
                else:
                    d2 = (cx - W / 2) ** 2 + (cy - H / 2) ** 2
                    rank = pixels / (1.0 + d2 / 900.0)

                if rank > best_rank:
                    best_rect = rect
                    best_rank = rank
                    best_score = pixels
            if best_rect is not None:
                x, y, w, h = best_rect
                return x + w / 2, y + h / 2, w / 2, best_score

    return None


def ai_score(img, cx, cy):
    if not ai_ready:
        return None
    W, H = img.width(), img.height()
    x = int(max(0, min(W - 48, cx - 24)))
    y = int(max(0, min(H - 48, cy - 24)))
    try:
        patch = img.copy(roi=(x, y, 48, 48))
        scores = model.predict([norm(patch)])[0].flatten().tolist()
        return scores[ball_idx]
    except Exception as e:
        print("AI err:", e)
        return None


def send_cmd(h, v):
    uart.write(bytes([ord(h), ord(v), 10]))


frame_cnt = 0
ai_cooldown_until = 0
last_reject = None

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
    accept = False

    if found is not None:
        bx, by, br, bm = found
        try_ai = frame_cnt >= ai_cooldown_until
        if (not try_ai) and last_reject is not None:
            d2 = (bx - last_reject[0]) ** 2 + (by - last_reject[1]) ** 2
            if d2 > AI_NEW_TARGET_JUMP * AI_NEW_TARGET_JUMP:
                try_ai = True
        if AI_ON and ai_ready and not confirmed and try_ai:
            s = ai_score(img, bx, by)
            if s is not None and s >= AI_CONFIRM:
                confirmed = True
                print("AI lock", round(s, 3), "at", int(bx), int(by))
            else:
                print("AI reject", None if s is None else round(s, 3),
                      "cand:", int(bx), int(by), int(br))
                if frame_cnt < 20:
                    try:
                        os.mkdir("/sdcard/reject")
                    except OSError:
                        pass
                    try:
                        img.copy(roi=(int(max(0, min(img.width() - 48, bx - 24))),
                                      int(max(0, min(img.height() - 48, by - 24))),
                                      48, 48)).save(
                            "/sdcard/reject/r_%02d.jpg" % frame_cnt)
                    except Exception as e:
                        print("save reject failed:", e)
                last_cx = None
                last_cy = None
                last_reject = (bx, by)
                ai_cooldown_until = frame_cnt + AI_RETRY_COOLDOWN
        if confirmed or not AI_ON or not ai_ready:
            accept = True

    if accept:
        last_cx, last_cy = bx, by
        last_r = br
        lost_cnt = 0
        delta_x = bx - img_center_x
        delta_y = by - img_center_y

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
            confirmed = False

    if FLIP_H:
        swap_h = {'a': 'c', 'c': 'a', 'b': 'd', 'd': 'b'}
        send1 = swap_h.get(send1, send1)
    if FLIP_V:
        swap_v = {'x': 'y', 'y': 'x', 'z': 'w', 'w': 'z'}
        send2 = swap_v.get(send2, send2)

    if accept:
        last_send1, last_send2 = send1, send2
    elif lost_cnt <= HOLD_ON_LOSS:
        # 短暂丢球
        send1, send2 = last_send1, last_send2

    if not DEBUG_ONLY_DELTA:
        send_cmd(send1, send2)

    frame_cnt += 1
    if frame_cnt % 10 == 0:
        if found is not None and accept:
            print('delta:', int(delta_x), int(delta_y),
                  'ball:', (int(bx), int(by), int(br)), 'score:', int(bm))
        else:
            print('delta:', int(delta_x), int(delta_y),
                  'ball: None blobs:', last_blob_count)
    if frame_cnt % 30 == 0:
        print('fps:', clock.fps(), 'send:', send1, send2,
              'confirmed:', confirmed)
