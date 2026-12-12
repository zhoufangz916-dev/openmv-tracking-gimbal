
import csi
import image
import gc
import os
import time

MODE = "pos"          # "pos" 正样本；"neg" 负样本
INTERVAL_MS = 300
QUALITY = 75

MANUAL_EXPOSURE_US = 21450
MANUAL_GAIN_DB = 20.0

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.GRAYSCALE)
csi0.framesize(csi.QVGA)

try:
    csi0.auto_gain(False, gain_db=MANUAL_GAIN_DB)
    csi0.auto_exposure(False, exposure_us=MANUAL_EXPOSURE_US)
    csi0.auto_whitebal(False)
except Exception as e:
    print("set fixed exp/gain failed:", e)

for _ in range(10):
    csi0.snapshot()


def _median(img, roi):
    try:
        st = img.get_statistics(roi=roi)
        m = getattr(st, 'median', None)
        return m() if callable(m) else m
    except Exception:
        return None


def _center_roi(img):
    W, H = img.width(), img.height()
    return (max(0, W // 2 - 60), max(0, H // 2 - 60), 120, 120)


img0 = csi0.snapshot().scale(hint=image.ROTATE_90)
print("capture exp:", MANUAL_EXPOSURE_US, "gain:", MANUAL_GAIN_DB,
      "center median:", _median(img0, _center_roi(img0)))

IMG_DIR = "/sdcard/patches6/" + MODE
try:
    os.mkdir("/sdcard/patches6")
except OSError:
    pass
try:
    os.mkdir(IMG_DIR)
except OSError:
    pass

n = 0
try:
    for f in os.listdir(IMG_DIR):
        if f.endswith(".jpg"):
            try:
                i = int(f.split("_")[-1][:-4])
                if i > n:
                    n = i
            except ValueError:
                pass
except OSError:
    pass

clock = time.clock()
last = time.ticks_ms()
print("capture ->", IMG_DIR, "start", n + 1)

while True:
    clock.tick()
    img = csi0.snapshot().scale(hint=image.ROTATE_90)
    W, H = img.width(), img.height()
    x = W // 2 - 24
    y = H // 2 - 24

    now = time.ticks_ms()
    if time.ticks_diff(now, last) >= INTERVAL_MS:
        last = now
        n += 1
        path = "%s/%s_%05d.jpg" % (IMG_DIR, MODE, n)
        try:
            img.save(path, roi=(x, y, 48, 48), quality=QUALITY)
        except Exception as e:
            print("save failed, retry:", e)
            try:
                img.copy(roi=(x, y, 48, 48)).save(path, quality=60)
            except Exception as e2:
                print("save failed again:", e2)
                n -= 1
        if n % 50 == 0:
            gc.collect()
        print("saved", n)

    img.draw_rectangle((x, y, 48, 48), color=255)
    img.draw_cross((W // 2, H // 2), color=255)
