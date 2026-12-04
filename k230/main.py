# 立创·庐山派 K230 无人机视觉，抛包时用电磁铁放沙包。
# K230 发给飞控 7 字节：0xAA，目标是否有效，err_x，err_y，0x55。偏差单位 cm，右为正，画面下方为正。
# 飞控发给 K230 11 字节：0xAA，状态，高度 cm，飞机 x，飞机 y，航向度，0x55。
# 状态：0 待机，1 起飞，2 巡逻，3 接近，4 抛包，5 返航，6 降落。没收到飞控时按巡逻、180 cm。
# 串口是丝印 2，GPIO11 发送，GPIO12 接收。电磁铁接排针 Pin7（GPIO2）。

import os
import time
import struct
import math
import gc

from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA, Pin

# ---------- 现场只改这一段 ----------
# 显示方式与官方显示画面例程一致，只改这一行：
# "VIRT" 在 CanMV IDE 帧缓冲区显示，"LCD" 是 3.1 寸屏，"HDMI" 是 MIPI 转 HDMI。
DISPLAY_MODE = "LCD"
EXPOSURE_US = 8000             # 曝光时间，微秒。火源中心发白、灰地发暗时再改小
BAUDRATE = 115200

# 分辨率跟着显示设备走。VIRT / HDMI 是 1080P，3.1 寸屏物理分辨率是 800x480。
if DISPLAY_MODE == "VIRT":
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080
elif DISPLAY_MODE == "LCD":
    DISPLAY_WIDTH = 800
    DISPLAY_HEIGHT = 480
elif DISPLAY_MODE == "HDMI":
    DISPLAY_WIDTH = 1920
    DISPLAY_HEIGHT = 1080
else:
    raise ValueError("未知的 DISPLAY_MODE，请选择 'VIRT', 'LCD' 或 'HDMI'")

# LAB：(L 最小, L 最大, A 最小, A 最大, B 最小, B 最大)
# 这盏火源中心是过曝的白黄色，外圈才是橙红。只找“纯红”会整团都滤掉。
# 两段阈值合并成一块：前一段是白/黄核心，后一段是橙红光晕。
FIRE_THRESHOLD = [
    (55, 100, -40, 45, -20, 127),
    (25, 100, 10, 127, 10, 127),
]
PAD_THRESHOLD = [(0, 28, -25, 25, -25, 25)]       # 低亮度，颜色接近灰黑

# 立创 GC2093 小镜头：焦距 4.3 mm，水平视场角 65°，垂直视场角 40°。
# 定焦 70 cm 是对焦距离，不是飞行高度。题目巡逻高度 18 dm = 180 cm。
# 相机朝下时，地面偏移 = 像素偏移 × 高度 / 焦距像素。
LENS_HFOV_DEG = 65
LENS_VFOV_DEG = 40
DEFAULT_HEIGHT_CM = 180
FOCAL_PX_X = (DISPLAY_WIDTH / 2.0) / math.tan(math.radians(LENS_HFOV_DEG / 2.0))
FOCAL_PX_Y = (DISPLAY_HEIGHT / 2.0) / math.tan(math.radians(LENS_VFOV_DEG / 2.0))

# 近距离测试时灯会占满画面。默认高度按 180 cm 算，整幅画面大约对应 200 cm，
# 上限必须大于这个值，否则大光团会被当成红停车区丢掉。
FIRE_MAX_CM = 250
LAND_MIN_CM = 30               # 起降区边长几分米，1.8 cm 的黑边线过不了
WHITE_MIN = 170                # 白街区外圈的 RGB 下限
BRIGHT_MIN = 200               # 灯心会过曝，喷绘红块不会这么亮
# 桌上调试时四周不是白街区。到正式场地、火源放进白色街区后再改成 True。
REQUIRE_WHITE_BLOCK = False
FIRE_PIXELS_MIN = 30
PAD_PIXELS_MIN = 200
CONFIRM_FRAMES = 5             # 巡逻中连续这么多帧才通知飞控脱离航线
TRACK_JUMP = 50                # 相邻帧中心跳过这么多像素，当成新目标重新计数
MISS_MAX = 8                   # 连续丢失这么多帧才放弃当前跟踪
BLACKLIST_CM = 80              # 抛包后火还亮着，这个半径内的红点不再认

# 电磁铁接 40 针排针 Pin7。标准版和 Lite 这一脚都是 GPIO2，旁边 Pin6、Pin9 是 GND。
# 不要接到丝印“2”的串口座，那两根是 GPIO11、GPIO12，已经给飞控串口。
# GPIO 只有 3.3V，不能直接驱动线圈。信号接 MOS 管或继电器模块的 IN，模块地和开发板共地，线圈另接电源。
# 常见高电平吸合模块保持 1。低电平触发的继电器模块把 MAGNET_HOLD 改成 0。
MAGNET_GPIO = 2
MAGNET_HOLD = 1                # 吸住沙包时的电平
DROP_AIM_CM = 15               # 火源离画面中心小于这个地面距离，才算瞄准
DROP_HOLD_FRAMES = 4           # 连续这么多帧都瞄准，才松开，避免抖一下就抛
# ------------------------------------

# 和飞控约定的任务状态。视觉只处理巡逻、接近、抛包、降落。
STATE_IDLE = 0
STATE_TAKEOFF = 1
STATE_PATROL = 2
STATE_APPROACH = 3
STATE_DROP = 4
STATE_RETURN = 5
STATE_LAND = 6

# 巡逻、接近、抛包里，火源对准画面中心就松开。没接飞控时默认是巡逻，桌上也能试抛。
DROP_STATES = (STATE_PATROL, STATE_APPROACH, STATE_DROP)
MAGNET_RELEASE = 0 if MAGNET_HOLD else 1

FRAME_HEAD = 0xAA
FRAME_TAIL = 0x55
TX_LEN = 7
RX_LEN = 11

sensor_id = 2                  # 官方颜色识别例程使用的摄像头编号
sensor = None
magnet = None
dropped = False

def clamp_i16(value):
    value = int(value)
    if value > 32767:
        return 32767
    if value < -32768:
        return -32768
    return value

def ground_cm(pixels, height_cm):
    if height_cm <= 0 or FOCAL_PX_X <= 0:
        return 0
    return pixels * height_cm / FOCAL_PX_X

def pixel_offset_cm(delta_px, focal_px, height_cm):
    if height_cm <= 0 or focal_px <= 0:
        return 0
    return delta_px * height_cm / focal_px

def near_blacklist(x_cm, y_cm, blacklist):
    limit = BLACKLIST_CM * BLACKLIST_CM
    for bx, by in blacklist:
        dx = x_cm - bx
        dy = y_cm - by
        if dx * dx + dy * dy <= limit:
            return True
    return False

def fire_world_cm(blob, img, height_cm, drone_x, drone_y, yaw_deg):
    dx = pixel_offset_cm(blob.cx() - img.width() // 2, FOCAL_PX_X, height_cm)
    dy = pixel_offset_cm(blob.cy() - img.height() // 2, FOCAL_PX_Y, height_cm)
    yaw = math.radians(yaw_deg)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    return drone_x + dx * cos_y - dy * sin_y, drone_y + dx * sin_y + dy * cos_y

def outside_white(img, blob):
    cx = blob.cx()
    cy = blob.cy()
    rx = blob.w() // 2 + 6
    ry = blob.h() // 2 + 6
    points = (
        (cx + rx, cy), (cx - rx, cy), (cx, cy + ry), (cx, cy - ry),
        (cx + rx, cy + ry), (cx - rx, cy - ry),
        (cx + rx, cy - ry), (cx - rx, cy + ry),
    )
    white = 0
    total = 0
    width = img.width()
    height = img.height()
    for x, y in points:
        if x < 0 or y < 0 or x >= width or y >= height:
            continue
        r, g, b = img.get_pixel(x, y)
        total += 1
        if r >= WHITE_MIN and g >= WHITE_MIN and b >= WHITE_MIN:
            white += 1
    return total > 0 and white * 2 >= total

def has_bright_core(img, blob):
    cx = blob.cx()
    cy = blob.cy()
    width = img.width()
    height = img.height()
    for x, y in ((cx, cy), (cx - 2, cy), (cx + 2, cy), (cx, cy - 2), (cx, cy + 2)):
        if x < 0 or y < 0 or x >= width or y >= height:
            continue
        r, g, b = img.get_pixel(x, y)
        if r >= BRIGHT_MIN or g >= BRIGHT_MIN or b >= BRIGHT_MIN:
            return True
    return False

def mark_fire(img, blob):
    cx = blob.cx()
    cy = blob.cy()
    radius = int(max(blob.w(), blob.h()) * 0.35)
    if radius < 16:
        radius = 16
    img.draw_circle(cx, cy, radius, color=(255, 0, 0), thickness=3)
    img.draw_cross(cx, cy, color=(255, 0, 0))
    text_x = cx - 32
    text_y = cy - radius - 36
    if text_x < 0:
        text_x = 0
    if text_y < 0:
        text_y = 0
    img.draw_string_advanced(text_x, text_y, 32, "火源", color=(255, 0, 0))

def touches_border(blob, img):
    if blob.x() <= 2 or blob.y() <= 2:
        return True
    if blob.x() + blob.w() >= img.width() - 2:
        return True
    if blob.y() + blob.h() >= img.height() - 2:
        return True
    return False

def select_fire(img, height_cm, drone_x, drone_y, yaw_deg, blacklist, prefer):
    blobs = img.find_blobs(
        FIRE_THRESHOLD,
        pixels_threshold=FIRE_PIXELS_MIN,
        area_threshold=FIRE_PIXELS_MIN,
        merge=True,
        margin=25,
    )
    best = None
    best_score = -1
    if not blobs:
        return None
    for blob in blobs:
        long_side = blob.w() if blob.w() > blob.h() else blob.h()
        short_side = blob.h() if blob.w() > blob.h() else blob.w()
        if long_side <= 0 or short_side / long_side < 0.4:
            continue
        if ground_cm(long_side, height_cm) > FIRE_MAX_CM:
            continue
        if blob.density() < 0.2:
            continue
        if touches_border(blob, img) and not has_bright_core(img, blob):
            continue
        if not has_bright_core(img, blob):
            continue
        if REQUIRE_WHITE_BLOCK and not outside_white(img, blob):
            continue
        world_x, world_y = fire_world_cm(blob, img, height_cm, drone_x, drone_y, yaw_deg)
        if near_blacklist(world_x, world_y, blacklist):
            continue
        if prefer is None:
            score = blob.pixels()
        else:
            score = -(abs(blob.cx() - prefer[0]) + abs(blob.cy() - prefer[1]))
        if best is None or score > best_score:
            best = blob
            best_score = score
    return best

def select_pad(img, height_cm):
    blobs = img.find_blobs(
        PAD_THRESHOLD,
        pixels_threshold=PAD_PIXELS_MIN,
        area_threshold=PAD_PIXELS_MIN,
        merge=True,
        margin=8,
    )
    best = None
    best_pixels = 0
    if not blobs:
        return None
    for blob in blobs:
        long_side = blob.w() if blob.w() > blob.h() else blob.h()
        short_side = blob.h() if blob.w() > blob.h() else blob.w()
        if long_side <= 0 or short_side / long_side < 0.35:
            continue
        if ground_cm(long_side, height_cm) < LAND_MIN_CM:
            continue
        if blob.pixels() > best_pixels:
            best = blob
            best_pixels = blob.pixels()
    return best

def read_fc(uart, rx_buf, fc, blacklist):
    try:
        data = uart.read()
    except Exception as exc:
        print("串口读取失败:", exc)
        return
    if not data:
        return
    if not isinstance(data, (bytes, bytearray)):
        data = bytes(data)
    rx_buf.extend(data)
    while len(rx_buf) >= RX_LEN:
        if rx_buf[0] != FRAME_HEAD:
            rx_buf.pop(0)
            continue
        if rx_buf[RX_LEN - 1] != FRAME_TAIL:
            rx_buf.pop(0)
            continue
        frame = bytes(bytearray(rx_buf[:RX_LEN]))
        del rx_buf[:RX_LEN]
        _, state, height, x_cm, y_cm, yaw, _ = struct.unpack("<BBHhhhB", frame)
        if state > STATE_LAND:
            continue
        # 刚离开抛包时飞机就在火上方，这个坐标里的红点以后不再认。
        if fc["state"] == STATE_DROP and state != STATE_DROP:
            blacklist.append((x_cm, y_cm))
        fc["state"] = state
        if height > 0:
            fc["height"] = height
        fc["x"] = x_cm
        fc["y"] = y_cm
        fc["yaw"] = yaw

def send_target(uart, valid, err_x, err_y):
    packet = struct.pack(
        "<BBhhB",
        FRAME_HEAD,
        1 if valid else 0,
        clamp_i16(err_x),
        clamp_i16(err_y),
        FRAME_TAIL,
    )
    try:
        uart.write(packet)
    except Exception as exc:
        print("串口发送失败:", exc)

def open_magnet():
    fpioa = FPIOA()
    fpioa.set_function(MAGNET_GPIO, getattr(FPIOA, "GPIO%d" % MAGNET_GPIO))
    pin = Pin(MAGNET_GPIO, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    pin.value(MAGNET_HOLD)
    print("电磁铁吸合 GPIO", MAGNET_GPIO)
    return pin

def update_magnet(state, valid, err_x, err_y, aim_hit):
    global dropped
    if dropped:
        return True, aim_hit
    aimed = (
        state in DROP_STATES
        and valid
        and abs(err_x) <= DROP_AIM_CM
        and abs(err_y) <= DROP_AIM_CM
    )
    if not aimed:
        return False, 0
    aim_hit += 1
    if aim_hit < DROP_HOLD_FRAMES or magnet is None:
        return False, aim_hit
    magnet.value(MAGNET_RELEASE)
    dropped = True
    print("电磁铁松开，抛投沙包")
    return True, aim_hit

def open_uart():
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    return UART(
        UART.UART2,
        baudrate=BAUDRATE,
        bits=UART.EIGHTBITS,
        parity=UART.PARITY_NONE,
        stop=UART.STOPBITS_ONE,
        timeout=0,
    )

def open_display():
    if DISPLAY_MODE == "VIRT":
        Display.init(Display.VIRT, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
    elif DISPLAY_MODE == "LCD":
        Display.init(Display.ST7701, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
    elif DISPLAY_MODE == "HDMI":
        Display.init(Display.LT9611, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

try:
    os.exitpoint(os.EXITPOINT_ENABLE)
    uart = open_uart()
    try:
        magnet = open_magnet()
    except Exception as exc:
        print("电磁铁初始化失败:", exc)
    sensor = Sensor(id=sensor_id)
    sensor.reset()
    if DISPLAY_HEIGHT == 1080:
        sensor.set_framesize(Sensor.FHD, chn=CAM_CHN_ID_0)
    else:
        sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    try:
        sensor.auto_exposure(False)
    except Exception as exc:
        print("关闭自动曝光失败:", exc)
    open_display()
    MediaManager.init()
    sensor.run()
    try:
        sensor.exposure(EXPOSURE_US)
        print("当前曝光", sensor.exposure(), "us")
    except Exception as exc:
        print("设置曝光失败:", exc)

    fc = {
        "state": STATE_PATROL,
        "height": DEFAULT_HEIGHT_CM,
        "x": 0,
        "y": 0,
        "yaw": 0,
    }
    rx_buf = []
    blacklist = []
    track = None                   # 上一帧火源中心，用来判断是不是同一目标
    hit = 0                        # 连续命中帧数
    miss = 0                       # 连续丢失帧数
    aim_hit = 0                    # 抛包时连续瞄准帧数
    frame_count = 0

    while True:
        os.exitpoint()
        try:
            read_fc(uart, rx_buf, fc, blacklist)
            img = sensor.snapshot(chn=CAM_CHN_ID_0)
            state = fc["state"]
            height_cm = fc["height"]
            target = None

            if state == STATE_PATROL or state == STATE_APPROACH or state == STATE_DROP:
                target = select_fire(
                    img, height_cm, fc["x"], fc["y"], fc["yaw"], blacklist, track
                )
                if target is None:
                    miss += 1
                    if miss > MISS_MAX:
                        hit = 0
                        track = None
                else:
                    miss = 0
                    cx = target.cx()
                    cy = target.cy()
                    if track is None or abs(cx - track[0]) > TRACK_JUMP or abs(cy - track[1]) > TRACK_JUMP:
                        hit = 1
                    else:
                        hit += 1
                    track = (cx, cy)
            else:
                hit = 0
                miss = 0
                track = None
                if state == STATE_LAND:
                    target = select_pad(img, height_cm)

            valid = 0
            err_x = 0
            err_y = 0
            if target is not None:
                confirmed = True
                if state == STATE_PATROL:
                    confirmed = hit >= CONFIRM_FRAMES
                if confirmed:
                    valid = 1
                    err_x = pixel_offset_cm(target.cx() - img.width() // 2, FOCAL_PX_X, height_cm)
                    err_y = pixel_offset_cm(target.cy() - img.height() // 2, FOCAL_PX_Y, height_cm)
                try:
                    if state == STATE_LAND:
                        img.draw_rectangle(target[0:4], color=(0, 255, 0))
                        img.draw_cross(target[5], target[6], color=(0, 255, 0))
                    else:
                        mark_fire(img, target)
                except Exception as exc:
                    print("绘制火源标记失败:", exc)

            try:
                img.draw_cross(img.width() // 2, img.height() // 2)
            except Exception as exc:
                print("绘制中心十字失败:", exc)
            send_target(uart, valid, err_x, err_y)
            dropped, aim_hit = update_magnet(state, valid, err_x, err_y, aim_hit)
            if dropped:
                try:
                    img.draw_string_advanced(8, 8, 32, "已抛投", color=(0, 255, 0))
                except Exception as exc:
                    print("绘制抛投标记失败:", exc)
            Display.show_image(img)

            frame_count += 1
            if frame_count % 30 == 0:
                print(
                    "state", state, "valid", valid,
                    "err_cm", int(err_x), int(err_y),
                    "drop", int(dropped),
                )
        except Exception as exc:
            print("本帧失败:", exc)
        gc.collect()

except KeyboardInterrupt as e:
    print("用户停止:", e)
except BaseException as e:
    print("异常:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
    try:
        uart.deinit()
    except Exception:
        pass
    try:
        if magnet is not None:
            magnet.value(MAGNET_RELEASE if dropped else MAGNET_HOLD)
    except Exception:
        pass
