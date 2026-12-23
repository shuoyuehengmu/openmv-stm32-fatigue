# -*- coding: utf-8 -*-
# =====================================================================
# OpenMV H7 Plus  疲劳检测主线  v9.3 (脱机自启 + 背屏视频流 + 眼裂/唇距 + UART 上报)
# ---------------------------------------------------------------------
# 链路: BlazeFace(/rom) 发现人脸 -> FaceMesh(/flash) 468点 ->
#       眼裂高度(上下眼睑距离)判闭眼 + 唇距/眼宽(mr)判哈欠
#       -> 疲劳状态计数 -> SPI LCD 128x160 状态显示。
#
# v8.0 (眼信号改为"上下眼睑距离", 用户拍板的最原始方案):
#   - 闭眼判据 = 归一化 EAR = 眼裂高度 / 眼宽(内外眼角距)
#     左眼 159/145, 右眼 386/374(上/下睑中点); 眼宽 33-133 / 362-263; 双眼取平均
#     用比值而非像素: 脸离镜头远近时 EAR 不变, 不会随距离误判
#   - 闭眼: EAR 跌破睁眼基线 93%; 回升到 96% 以上才解除(滞回)
#     基线只快速跟高、缓慢衰减, 不会因闭眼或距离变化卡死
#   - 张嘴: mr=唇距13-14/眼宽 判据保留(QQVGA2阈值0.25, QVGA按纵横比0.6缩放为0.15)
#   - 传感器改 QVGA 320x240 供高清内部演算; LCD 128x160 用独立 disp
#     缓冲只画状态大字(客户可视化); 十字标注画在 QVGA 帧上供 IDE 查看
#
# 真机验证结论(沿用 v7.x 校准轮):
#   - 468 点稳定; 哈欠可测 mr 正常<=0.15 vs 张嘴>=0.35
#   - 判张嘴必须用归一化 mr(绝对唇距随距离变化会误触)
#   - 疲劳结算: 张嘴段>=YAWN_MIN_S -> drowsy+1;
#     闭眼段>=EYE_SEG_MIN_S -> drowsy+1
#
# 阈值常量(标定后在此调整):
#   EAR_CLOSE_RATIO / EAR_OPEN_RATIO / EYE_SEG_MIN_S / MOUTH_RATIO / YAWN_MIN_S
#
# v9.0 (与 STM32F103C8T6 串口联调):
#   - OpenMV UART3 = P4(TX) / P5(RX) (与 LCD 的 P0/P1 不冲突), 115200 8N1
#     接线: OpenMV P4 -> STM32 PA10(RX); OpenMV P5 -> STM32 PA9(TX); 共地
#   - OpenMV -> STM32: 报警状态"翻转"时发 1 字节
#       0xB1 = 报警(哈欠或闭眼, 统一为一个码)
#       0xB0 = 报警解除, 回正常
#   - STM32 -> OpenMV: 0xA1 = 复位(清零计数与基线, 重新开始判断)
#   - 平时不占串口(只在翻转瞬间发), 不刷屏
#
# v9.1 (脱机演示 + 背面 LCD 显示实时视频流):
#   - LCD 从"仅状态大字"改为"实时视频 + 状态叠加":
#     每帧把 QVGA(320x240) 居中裁剪成 4:5(192x240) 再等比缩放到 128x160,
#     无拉伸变形且铺满背屏; 再在画面上叠加状态字/眼裂/mr 等调试信息
#   - 脱机: 脚本无 IDE 依赖; 在 IDE 里 "工具 -> 将打开的脚本保存到 OpenMV Cam
#     (存为 main.py)" 后, 断电重新上电即自动运行, 无需点运行按钮
#
# v9.2 (判据稳健性):
#   - 眼判据 = 上下眼睑距离 + 自适应基线(只跟踪睁眼帧)
#   - 长时长门限(闭眼1.5s/张嘴2.0s) + 事件锁存, 滤除眨眼与瞬时表情
#
# v9.3 (与 STM32 联调闭环 + 标注升级):
#   - 新增人脸状态上报 0xB2(有人脸) / 0xB3(无人脸), 翻转即发 + 1s 心跳重发
#   - 背屏标注升级: 双眼 6 点轮廓、外唇 20 点轮廓 + 判据量测线(所见即所算)
#   - 背屏新增左右眼独立眼裂高度, 便于现场标定与故障归因
#
# 让位钩子: /flash 存在 "flashme" 文件则退到 REPL 供免断电重烧。
#   (脱机演示时该文件不存在, 不影响开机自启)
# =====================================================================

import os
import gc
import sensor
import image
import time
import ml
import display
import pyb
from ml.preprocessing import Normalization
from ml.postprocessing.mediapipe import BlazeFace
from ml.postprocessing.mediapipe import FaceLandmarks

# ---------------- 可调参数 ----------------
BLAZE_TH = 0.25        # BlazeFace 检出阈值
LM_TH = 0.0            # FaceLandmarks 阈值(0=放行全部点, 几何校验兜底)
ROI_MARGIN = 0.10      # 喂 FaceMesh 时人脸框外扩比例
MAX_LOST = 3           # 丢检后最大续跟踪帧数
LM_EVERY = 2           # FaceMesh 每 N 帧跑一次(提帧率, 中间帧沿用上组点)
MIN_FACE = 2500        # QVGA 下脸面积下限(过小=太远, 不判)
# ---- 眼判据(上下眼睑距离, 最原始) ----
LE_LID = (159, 145)    # 左眼 上睑中点/下睑中点(标准 EAR 测点)
RE_LID = (386, 374)    # 右眼 上睑中点/下睑中点
EAR_CLOSE_RATIO = 0.93  # EAR 跌破睁眼基线的 93% 判闭眼
EAR_OPEN_RATIO  = 0.96  # EAR 回升到基线的 96% 以上才解除(滞回)
EYE_SEG_MIN_S = 1.5    # 连续闭眼>=1.5s 记一次"持续闭眼段"(眨眼滤除)
# ---- 嘴判据(保留) ----
MOUTH_RATIO = 0.15     # mr=唇距13-14/眼宽: QVGA下超过判张嘴(纵横比0.6缩放后)
YAWN_MIN_S = 2.0       # 张嘴持续>=2.0s 记一次哈欠(触发疲劳+1)
# ---- 其它 ----
PERC_WIN = 30          # PERCLOS 滑动窗口帧数(近似, 仅显示用)
PRINT_EVERY = 10       # 每 N 帧串口打印一行

# FaceMesh 眼角索引(嘴部 mr 归一化分母用: 眼宽=内外眼角距)
LE = (33, 133)
RE = (362, 263)
MOUTH_UP, MOUTH_DOWN = 13, 14

# FaceMesh 轮廓索引(可视化标注用, 取自 MediaPipe 官方拓扑)
# 眼部 16 点闭合轮廓(MediaPipe 标准睑缘环, 比 6 点更贴合; 闭眼时点会自然收拢)
EYE_L   = (33, 7, 163, 144, 145, 153, 154, 155,
           133, 173, 157, 158, 159, 160, 161, 246)
EYE_R   = (263, 249, 390, 373, 374, 380, 381, 382,
           362, 398, 384, 385, 386, 387, 388, 466)
LIP_OUT = (61, 146, 91, 181, 84, 17, 314, 405, 321, 375,
           291, 409, 270, 269, 267, 0, 37, 39, 40, 185)  # 外唇 20 点闭合轮廓

# ---- 与 STM32(F103C8T6) 串口通信 ----
UART_ID = 3            # UART3: P4=TX -> STM32 PA10(RX); P5=RX <- STM32 PA9(TX)
UART_BAUD = 115200     # 8N1
CMD_RESET = 0xA1       # STM32 -> OpenMV: 复位, 重新开始判断
ALARM_ON = 0xB1        # OpenMV -> STM32: 报警(哈欠或闭眼, 统一一个码)
ALARM_OFF = 0xB0       # OpenMV -> STM32: 报警解除, 回正常
FACE_ON = 0xB2         # OpenMV -> STM32: 检测到人脸
FACE_OFF = 0xB3        # OpenMV -> STM32: 人脸丢失
FACE_HB_MS = 1000      # 人脸状态心跳重发周期(ms): 防单字节丢失导致漏判

print("FATIGUE MAIN v9.3 (offline+LCD-video+face-report, LM_EVERY=%d)" % LM_EVERY)

# 启动让位: 检测到烧录标记则退出到 REPL, 不做视频流
print("[stage] flashme check")
try:
    os.stat("/flash/flashme")
    os.remove("/flash/flashme")
    print("[flashme] booting to REPL for reflash")
    raise SystemExit
except OSError:
    pass

print("[stage] sensor.reset")
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)      # 320x240, 高清内部演算
sensor.skip_frames(time=1500)
print("[stage] sensor ok")

print("[stage] load blazeface")
gc.collect()
print("[stage] mem_free=%dKB" % (gc.mem_free() // 1024))
det = ml.Model("/rom/blazeface_front_128.tflite",
               postprocess=BlazeFace(threshold=BLAZE_TH))
print("det ok")
print("[stage] load landmarks")
gc.collect()
lm = ml.Model("/flash/face_landmarks_192.tflite",
              postprocess=FaceLandmarks(threshold=LM_TH))
print("lm ok")

print("[stage] lcd init")
lcd = display.SPIDisplay()   # 128x160 背面屏; 每帧写入缩放后的实时画面
print("[stage] lcd ok")

# 与 STM32 通信口: UART3 (P4=TX / P5=RX), 与 LCD 占用的 P0/P1 不冲突
print("[stage] uart init")
uart = pyb.UART(UART_ID, UART_BAUD)
print("uart3 ok P4=TX P5=RX @%d" % UART_BAUD)
print("[stage] enter main loop")

WHITE = (255, 255, 255)
GREEN = (0, 255, 0)
YELLOW = (255, 255, 0)
RED = (255, 0, 0)


def clamp_roi(roi, w, h):
    x, y, rw, rh = roi
    x = max(0, min(x, w - 1))
    y = max(0, min(y, h - 1))
    rw = min(rw, w - x)
    rh = min(rh, h - y)
    return None if (rw < 8 or rh < 8) else (x, y, rw, rh)


def dist(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return (dx * dx + dy * dy) ** 0.5


def draw_loop(im, kp, idx, col, w, h):
    """按索引序列首尾相接画闭合轮廓(眼/嘴标注); 坐标裁剪到画面内"""
    n = len(idx)
    for i in range(n):
        a = kp[idx[i]]
        b = kp[idx[(i + 1) % n]]
        ax = int(a[0]); ay = int(a[1])
        bx = int(b[0]); by = int(b[1])
        ax = 0 if ax < 0 else (w - 1 if ax >= w else ax)
        ay = 0 if ay < 0 else (h - 1 if ay >= h else ay)
        bx = 0 if bx < 0 else (w - 1 if bx >= w else bx)
        by = 0 if by < 0 else (h - 1 if by >= h else by)
        im.draw_line((ax, ay, bx, by), color=col, thickness=2)


def draw_measure(im, kp, i, j, col, w, h):
    """画一条量测连线(如 上睑-下睑 = 眼裂高度, 上唇-下唇 = 唇距)"""
    a = kp[i]
    b = kp[j]
    ax = int(a[0]); ay = int(a[1])
    bx = int(b[0]); by = int(b[1])
    ax = 0 if ax < 0 else (w - 1 if ax >= w else ax)
    ay = 0 if ay < 0 else (h - 1 if ay >= h else ay)
    bx = 0 if bx < 0 else (w - 1 if bx >= w else bx)
    by = 0 if by < 0 else (h - 1 if by >= h else by)
    im.draw_line((ax, ay, bx, by), color=col, thickness=1)


def geo_ok(kp):
    """点云粗检: 双眼距在合理带、双眼近水平、嘴在眼下方(滤乱点/非脸)"""
    el = ((kp[33][0] + kp[133][0]) / 2.0, (kp[33][1] + kp[133][1]) / 2.0)
    er = ((kp[362][0] + kp[263][0]) / 2.0, (kp[362][1] + kp[263][1]) / 2.0)
    mo = ((kp[13][0] + kp[14][0]) / 2.0, (kp[13][1] + kp[14][1]) / 2.0)
    d = dist(el, er)
    if not (10.0 <= d <= 240.0):
        return False
    if abs(el[1] - er[1]) / max(d, 1.0) > 1.0:
        return False
    if mo[1] < (el[1] + er[1]) / 2.0 - 5.0:
        return False
    return True


def reset_seg():
    """闭眼段状态清零"""
    global seg_active, seg_t0, seg_done
    seg_active = False
    seg_t0 = 0
    seg_done = False


def reset_mouth():
    """张嘴段状态清零"""
    global mouth_open, mouth_t0, mouth_done
    mouth_open = False
    mouth_t0 = 0
    mouth_done = False


def send_byte(b):
    """往 UART3 发一个字节给 STM32"""
    uart.write(bytes([b]))


def do_reset():
    """收到 STM32 的 0xA1: 清零计数/基线/各段状态, 等于重新开始判断"""
    global drowsy, yawns, eye_closed, ear_base, alarm_sent
    drowsy = 0
    yawns = 0
    eye_closed = False
    ear_base = 0.0
    reset_seg()
    reset_mouth()
    del closed_buf[:]
    alarm_sent = False
    print("[UART] RX 0x%02X reset -> restart" % CMD_RESET)


# EMA 帧时长(s): 平滑显示真实刷新率(clock.fps 遇 LM 卡帧会乱跳)
ema_dt = 0.05
prev_ms = 0
frame = 0
drowsy = 0            # 疲劳事件总计数: 哈欠/闭眼段 各+1
yawns = 0             # 哈欠事件计数
seg_active = False    # 是否处于持续闭眼段
seg_t0 = 0            # 闭眼段起始 ticks_ms
seg_done = False      # 本次闭眼段是否已计过疲劳
mouth_open = False    # 是否处于持续张嘴状态
mouth_t0 = 0          # 张嘴起始 ticks_ms
mouth_done = False    # 本次张嘴段是否已计过哈欠
closed_buf = []       # 最近 PERC_WIN 帧闭眼标记 -> PERCLOS(近似)
track_roi = None      # 上帧有效人脸 ROI(跟踪用)
track_lost = 0
eye_closed = False    # 闭眼状态(带滞回)
ear = 0.0             # 归一化眼裂比 EAR(眼裂高/眼宽), 与距离无关
ear_base = 0.0        # 睁眼 EAR 基线: 快速跟高、缓慢衰减(0=未初始化)
alarm_sent = False    # 上次已同步给 STM32 的报警状态(用于边沿检测)
face_sent = False     # 上次已同步给 STM32 的人脸状态(用于边沿检测)
face_tx_ms = 0        # 上次发送人脸状态的时间(心跳计时)

# ---- 跨 LM 帧缓存: 中间帧沿用上组点, 画面/判据不卡 ----
last_kp = None
have_last = False
c_gap = 0.0           # 缓存 眼裂高度(上下眼睑距离均值, px)
c_gap_l = 0.0         # 缓存 左眼裂高度(单眼, px)
c_gap_r = 0.0         # 缓存 右眼裂高度(单眼, px)
c_ear = 0.0           # 缓存 EAR(双眼平均)
c_ear_l = 0.0         # 缓存 左眼 EAR(仅显示)
c_ear_r = 0.0         # 缓存 右眼 EAR(仅显示)
c_mr = 0.0            # 缓存 mr
c_mp = 0.0            # 缓存 mp(唇距px)
c_n = 0               # 缓存点数量
c_r = None            # 缓存人脸框

# 耗时统计
acc_det = 0
acc_lm = 0
acc_cnt = 0
lm_frames_run = 0

while True:
    now_ms = time.ticks_ms()
    if prev_ms:
        ema_dt = ema_dt * 0.9 + 0.1 * (time.ticks_diff(now_ms, prev_ms) / 1000.0)
    prev_ms = now_ms
    frame += 1
    img = sensor.snapshot()
    gc.collect()
    W, H = img.width(), img.height()

    # 0) 接收 STM32 命令(非阻塞): 0xA1 = 复位重新开始
    try:
        nb = uart.any()
        if nb:
            d = uart.read(nb)
            if d:
                for cb in d:
                    if cb == CMD_RESET:
                        do_reset()
    except Exception:
        pass

    need_lm = (frame % LM_EVERY == 0)

    # 1) 人脸发现(BlazeFace) —— 每帧都跑
    t_a = time.ticks_ms()
    faces = det.predict([img])
    big = [f for f in faces if f[0][2] * f[0][3] >= MIN_FACE]
    if big:
        big.sort(key=lambda fc: fc[0][2] * fc[0][3], reverse=True)
        r, _ = big[0][0], big[0][1]
        x, y, rw, rh = r
        m = int(max(rw, rh) * ROI_MARGIN)
        roi = clamp_roi((x - m, y - m, rw + 2 * m, rh + 2 * m), W, H)
        if roi is None:
            roi = (0, 0, W, H)
        track_roi = roi
        track_lost = 0
    elif track_roi is not None and track_lost < MAX_LOST:
        x, y, rw, rh = track_roi
        m = max(4, int(max(rw, rh) * 0.10))
        roi = clamp_roi((max(0, x - m), max(0, y - m),
                         rw + 2 * m, rh + 2 * m), W, H) or track_roi
        track_lost += 1
    else:
        roi = None
    t_b = time.ticks_ms()
    acc_det += time.ticks_diff(t_b, t_a)

    lm_ms = 0
    gap = c_gap
    ear = c_ear
    mouthpx = c_mp
    mratio = c_mr
    perc = 0.0

    if roi is not None and need_lm:
        # 2) FaceMesh 468 点(仅 LM_EVERY 帧)
        t_c = time.ticks_ms()
        marks = lm.predict([Normalization(roi=roi)(img)])
        lm_ms = time.ticks_diff(time.ticks_ms(), t_c)
        acc_lm += lm_ms
        lm_frames_run += 1
        if marks:
            mr_, ms_, kp = marks[0]
            n_mesh = len(kp) if kp is not None else 0
            if geo_ok(kp):
                last_kp = kp
                have_last = True
                # 眼裂高度 = 上下眼睑距离(双眼平均)
                c_gap_l = dist(kp[LE_LID[0]], kp[LE_LID[1]])
                c_gap_r = dist(kp[RE_LID[0]], kp[RE_LID[1]])
                c_gap = (c_gap_l + c_gap_r) / 2.0
                # 嘴部(保留原逻辑): mr = 唇距 / 眼宽(双眼平均)
                inter = (dist(kp[LE[0]], kp[LE[1]]) +
                         dist(kp[RE[0]], kp[RE[1]])) / 2.0
                c_mp = dist(kp[MOUTH_UP], kp[MOUTH_DOWN])
                if inter > 1e-6:
                    c_mr = c_mp / inter
                    c_ear_l = c_gap_l / inter      # 眼裂高/眼宽: 与距离无关
                    c_ear_r = c_gap_r / inter
                    c_ear = (c_ear_l + c_ear_r) / 2.0
                else:
                    c_mr = c_ear_l = c_ear_r = c_ear = 0.0
                c_n = n_mesh
                c_r = r
        gap, ear, mouthpx, mratio = c_gap, c_ear, c_mp, c_mr
    elif roi is None:
        # 3) 无人脸(含跟踪结束): 清零
        have_last = False
        last_kp = None
        c_r = None
        c_gap = c_mr = c_mp = 0.0
        c_gap_l = c_gap_r = 0.0
        c_ear = c_ear_l = c_ear_r = 0.0
        c_n = 0
        eye_closed = False
        ear_base = 0.0
        reset_seg()
        reset_mouth()
        track_roi = None
        track_lost = 0

    # ==== 疲劳判据(墙钟秒; 仅有点数据时推进) ====
    if have_last:
        now = time.ticks_ms()

        # 闭眼判定: EAR 归一化(与远近无关), 判据为"相对睁眼基线的下降"
        # 基线只快速跟高、回落极慢, 闭眼不会把基线带下去
        if ear_base <= 0:
            ear_base = ear
        elif ear > ear_base:
            ear_base = ear_base * 0.9 + ear * 0.1
        else:
            ear_base = ear_base * 0.999 + ear * 0.001
        if eye_closed:
            if ear > ear_base * EAR_OPEN_RATIO:
                eye_closed = False
        else:
            if ear < ear_base * EAR_CLOSE_RATIO:
                eye_closed = True
        closed = eye_closed

        closed_buf.append(1 if closed else 0)
        if len(closed_buf) > PERC_WIN:
            closed_buf.pop(0)
        perc = sum(closed_buf) / float(len(closed_buf))

        # 1) 持续闭眼段 -> 嗜睡事件
        if closed:
            if not seg_active:
                seg_active = True
                seg_t0 = now
                seg_done = False
            if (not seg_done) and \
               (time.ticks_diff(now, seg_t0) / 1000.0) >= EYE_SEG_MIN_S:
                seg_done = True
                drowsy += 1
                print("DROWSY seg#%d start ear=%.2f gap=%.0f" %
                      (drowsy, ear, gap))
        else:
            if seg_active:
                print("DROWSY seg#%d end dur=%.1fs" %
                      (drowsy, time.ticks_diff(now, seg_t0) / 1000.0))
            reset_seg()

        # 2) 张嘴(哈欠)事件(独立触发疲劳)
        if mratio >= MOUTH_RATIO:
            if not mouth_open:
                mouth_open = True
                mouth_t0 = now
                mouth_done = False
            if (not mouth_done) and \
               (time.ticks_diff(now, mouth_t0) / 1000.0) >= YAWN_MIN_S:
                mouth_done = True
                yawns += 1
                drowsy += 1
                print("FATIGUE #%d by-YAWN dur=%.1fs" %
                      (drowsy, time.ticks_diff(now, mouth_t0) / 1000.0))
        else:
            reset_mouth()
    else:
        reset_seg()
        reset_mouth()

    # ==== 人脸状态同步 STM32(翻转立即发; 平时每 FACE_HB_MS 心跳重发) ====
    if have_last != face_sent or \
       time.ticks_diff(now_ms, face_tx_ms) >= FACE_HB_MS:
        changed = (have_last != face_sent)
        face_sent = have_last
        face_tx_ms = now_ms
        send_byte(FACE_ON if have_last else FACE_OFF)
        if changed:
            print("[UART] TX 0x%02X %s" %
                  (FACE_ON if have_last else FACE_OFF,
                   "FACE" if have_last else "NOFACE"))

    # ==== 报警状态同步 STM32(仅在翻转瞬间发一字节, 平时静默) ====
    alarm_now = have_last and (seg_done or mouth_done)
    if alarm_now != alarm_sent:
        alarm_sent = alarm_now
        send_byte(ALARM_ON if alarm_now else ALARM_OFF)
        print("[UART] TX 0x%02X %s" %
              (ALARM_ON if alarm_now else ALARM_OFF,
               "ALARM" if alarm_now else "CLEAR"))

    # ==== 状态字(供 LCD 叠加 与 IDE 标注共用) ====
    if not have_last:
        st = "NOFACE"
        scol = WHITE
    else:
        sleepy = seg_done or mouth_done
        if sleepy:
            st = "SLEEP"
        elif mouth_open:
            st = "YAWN%.1f" % (time.ticks_diff(time.ticks_ms(), mouth_t0) / 1000.0)
        elif seg_active:
            st = "CLOSE%.1f" % (time.ticks_diff(time.ticks_ms(), seg_t0) / 1000.0)
        else:
            st = "OPEN"
        scol = RED if (sleepy or seg_active or mouth_open) else GREEN

    # ==== QVGA 帧标注: 眼/嘴完整轮廓 + 判据量测线 ====
    if have_last and last_kp is not None:
        kp = last_kp
        if c_r is not None:
            img.draw_rectangle(c_r, color=YELLOW, thickness=2)
        # 双眼: 6 点闭合轮廓(绿); 红线 = 上下眼睑量测位(即 gap 的来源)
        draw_loop(img, kp, EYE_L, GREEN, W, H)
        draw_loop(img, kp, EYE_R, GREEN, W, H)
        draw_measure(img, kp, LE_LID[0], LE_LID[1], RED, W, H)
        draw_measure(img, kp, RE_LID[0], RE_LID[1], RED, W, H)
        # 嘴: 20 点外唇闭合轮廓(黄); 红线 = 上下唇量测位(即 mr 的分子)
        draw_loop(img, kp, LIP_OUT, YELLOW, W, H)
        draw_measure(img, kp, MOUTH_UP, MOUTH_DOWN, RED, W, H)
        img.draw_string((2, 2), "%s E%.2f b%.2f mr%.2f" %
                        (st, ear, ear_base, mratio),
                        color=scol, scale=1)

    # ==== 背面 LCD: 实时视频流 + 状态叠加 ====
    # 居中裁出 4:5 区域(320x240 -> 192x240)再等比缩放到 128x160:
    # 不拉伸变形, 画面铺满背屏(两侧各裁掉 64px)
    view = img.copy(x_scale=0.66667, y_scale=0.66667, roi=(64, 0, 192, 240))
    view.draw_string((2, 2), st, color=scol, scale=2)
    view.draw_string((2, 24), "E%.2f b%.2f" % (ear, ear_base),
                     color=WHITE, scale=1)
    view.draw_string((2, 38), "mr%.2f D%d Y%d" % (mratio, drowsy, yawns),
                     color=YELLOW, scale=1)
    view.draw_string((2, 52), "L%.2f R%.2f" % (c_ear_l, c_ear_r),
                     color=WHITE, scale=1)
    lcd.write(view)

    acc_cnt += 1
    if frame % PRINT_EVERY == 0:
        av_det = acc_det / max(acc_cnt, 1)
        av_lm = acc_lm / max(lm_frames_run, 1)
        print("f%d det=%dms lm=%dms lmn=%d ear=%.3f base=%.3f mr=%.2f D%d Y%d A%d %.1ffps mem=%.0fKB" %
              (frame, av_det, av_lm, lm_frames_run, ear, ear_base, mratio,
               drowsy, yawns, 1 if alarm_sent else 0, 1.0 / ema_dt,
               gc.mem_free() / 1024.0))
        acc_det = 0
        acc_lm = 0
        acc_cnt = 0
        lm_frames_run = 0