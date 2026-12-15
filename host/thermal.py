# -*- coding: utf-8 -*-
"""红外测温（MLX90640 via 单片机串口）

分工：
  单片机  : I2C 读 768 点 -> 温补 -> 算峰值 -> 打包成 782 字节帧
  本模块  : 收帧校验 -> 解出 24x32 温度矩阵 -> 热点判定 -> 行号映射楼层 -> 出图

不依赖 cv2 的部分（协议解析、楼层映射、热点算法）可以离线单元测试。
"""
from __future__ import print_function

import struct
import time

import numpy as np

# ---------------- 协议 ----------------
MAGIC = b"\x5a\xa5"
VERSION = 1
ROWS, COLS = 24, 32
PIX = ROWS * COLS
FRAME_LEN = 2 + 1 + 1 + 2 + 2 + 2 + 1 + 1 + PIX + 2      # 782
SCALE = 0.5
OFFSET = -20.0


def q_to_temp(q):
    return q * SCALE + OFFSET


def temp_to_q(t):
    q = int(round((t - OFFSET) / SCALE))
    return max(0, min(255, q))


def crc16_ccitt(data, crc=0xFFFF):
    for ch in bytearray(data):
        crc ^= (ch << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


class ThermalFrame(object):
    __slots__ = ("temps", "ta", "tmax", "prow", "pcol", "seq", "valid", "stamp")

    def __init__(self, temps, ta, tmax, prow, pcol, seq, valid):
        self.temps = temps          # (24, 32) float 摄氏度
        self.ta = ta                # 环境温度
        self.tmax = tmax            # 传感器报的最高温
        self.prow = prow
        self.pcol = pcol
        self.seq = seq
        self.valid = valid
        self.stamp = time.time()


def parse_frame(buf):
    """buf 必须正好是 FRAME_LEN 字节。返回 ThermalFrame 或 None"""
    if len(buf) != FRAME_LEN:
        return None
    if buf[0:2] != MAGIC:
        return None
    if crc16_ccitt(buf[:FRAME_LEN - 2]) != struct.unpack("<H", buf[-2:])[0]:
        return None
    ver = buf[2]
    if ver != VERSION:
        return None
    flags, seq, ta, tmax, prow, pcol = struct.unpack("<BHHHBB", buf[3:12])
    px = np.frombuffer(buf[12:12 + PIX], dtype=np.uint8).astype(np.float32)
    temps = px * SCALE + OFFSET
    return ThermalFrame(temps.reshape(ROWS, COLS), ta / 100.0, tmax / 100.0,
                        prow, pcol, seq, bool(flags & 0x01))


def build_frame(temps2d, ta, seq=0, valid=True):
    """反向打包，给模拟器和单元测试用"""
    t = np.asarray(temps2d, dtype=np.float32)
    px = np.clip(np.round((t - OFFSET) / SCALE), 0, 255).astype(np.uint8)
    i = int(np.argmax(t))
    prow, pcol = i // COLS, i % COLS
    body = MAGIC + struct.pack("<BBHHHBB", VERSION,
                               0x01 if valid else 0x00, seq,
                               int(round(ta * 100)), int(round(float(t.max()) * 100)),
                               prow, pcol) + px.tobytes()
    return body + struct.pack("<H", crc16_ccitt(body))


# ---------------- 楼层映射 ----------------
# (起始行, 结束行, 楼层)，行 0 在最上面 = 最高层。
# 这组值必须现场标定，默认值只是占位。
DEFAULT_BANDS = [
    (0, 5, 4),
    (6, 11, 3),
    (12, 17, 2),
    (18, 23, 1),
]


def floor_of_row(row, bands=None):
    bands = bands or DEFAULT_BANDS
    for r0, r1, fl in bands:
        if r0 <= row <= r1:
            return fl
    return None


# ---------------- 热点 ----------------
def _box3(a):
    """3x3 均值，压掉单像素噪声"""
    p = np.pad(a, 1, mode="edge")
    s = np.zeros_like(a)
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            s += p[dy:dy + a.shape[0], dx:dx + a.shape[1]]
    return s / 9.0


def find_hotspot(temps, ta, thresh=10.0, use_box=True):
    """绝对温度判定：热点 = 平滑后的最高温超过 (ta + thresh)

    调用前 temps 必须是【标定后的绝对温度】（pick_floor 内部会自动标定）。
    异常楼层比正常楼层高约 20 度，thresh 默认 10 度，余量充足；
    双重 3x3 平滑压掉棋盘格后，残留的非均匀性只有 2~3 度，不会误判。
    """
    a = np.asarray(temps, dtype=np.float32)
    sm = _box3(_box3(a)) if use_box else a
    i = int(np.argmax(sm))
    row, col = i // a.shape[1], i % a.shape[1]
    tmax = float(a.max())
    tsm = float(sm[row, col])
    mask = sm >= (ta + thresh)
    return {
        "hot": bool(tsm >= ta + thresh),
        "row": row,
        "col": col,
        "tmax": tmax,
        "tpeak_smooth": tsm,
        "tmean": float(a.mean()),
        "baseline": float(ta),
        "ta": ta,
        "thresh": thresh,
        "area": int(mask.sum()),
        "mask": mask,
    }


def pick_floor(temps, ta, thresh=10.0, bands=None):
    """标定成绝对温度后判楼层。返回 (floor 或 None, hotspot dict)"""
    corrected, _ = calibrate(temps, ta)
    hs = find_hotspot(corrected, ta, thresh)
    if not hs["hot"]:
        return None, hs
    return floor_of_row(hs["row"], bands), hs


# ---------------- 数据源 ----------------
class SimThermal(object):
    """模拟数据源：没接硬件也能把整条流程跑通"""

    def __init__(self, ta=24.0, floor=2, delta=20.0):   # 20 度：对齐真实"异常楼层高约20度"
        self.ta = ta
        self.floor = floor
        self.delta = delta
        self.seq = 0

    def read_frame(self):
        t = np.full((ROWS, COLS), self.ta, np.float32)
        t += np.random.normal(0, 0.15, t.shape).astype(np.float32)
        row = 8 if self.floor == 3 else (2 if self.floor == 4 else (14 if self.floor == 2 else 20))
        t[row - 2:row + 2, 12:20] += self.delta
        self.seq += 1
        return parse_frame(build_frame(t, self.ta, self.seq))

    def close(self):
        pass


class SerialThermal(object):
    """真实数据源：从单片机串口收帧

    读法要点（不这么做画面会一顿一顿的）：
      * 用 in_waiting 批量取走缓冲，避免逐字节阻塞
      * 反复解析，只保留【最后一帧】返回 —— 串口积压的旧帧直接丢掉，
        这样显示/判定拿到的永远是最新数据
      * 帧头对不上就丢一个字节继续找，不会卡死
    """

    def __init__(self, port="/dev/mlx90640", baud=460800, timeout=0.05):
        import serial
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.bad_crc = 0
        self.frames_ok = 0
        self.dropped = 0
        self._last_seq = None

    def read_frame(self, max_tries=60):
        """返回最新的一帧；一段时间内没有新帧则返回 None"""
        for _ in range(max_tries):
            try:
                n = self.ser.in_waiting
            except Exception:
                n = 0
            if n:
                try:
                    self.buf.extend(self.ser.read(n))
                except Exception:
                    pass
            else:
                try:
                    chunk = self.ser.read(1)
                except Exception:
                    # 串口瞬态错误（device disconnected / multiple access），
                    # 当没读到处理，别让 task_temp 崩掉
                    chunk = b""
                if chunk:
                    self.buf.extend(chunk)

            last = None
            while True:
                i = self.buf.find(MAGIC)
                if i < 0:
                    if len(self.buf) > 2:
                        del self.buf[:-1]
                    break
                if i > 0:
                    del self.buf[:i]
                if len(self.buf) < FRAME_LEN:
                    break
                f = parse_frame(bytes(self.buf[:FRAME_LEN]))
                if f is None:
                    self.bad_crc += 1
                    del self.buf[:1]
                    continue
                last = f
                del self.buf[:FRAME_LEN]

            if last is not None:
                self.frames_ok += 1
                if self._last_seq is not None:
                    gap = (last.seq - self._last_seq - 1) & 0xFFFF
                    if gap:
                        self.dropped += gap
                self._last_seq = last.seq
                return last
        return None

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def calibrate(temps, ta):
    """一阶偏移标定：把画面中位数对齐到传感器 TA，得到近似绝对温度

    克隆模块像素整体偏低（实测低约 7 度），但传感器自带的 TA 读得准。
    场景里多数像素是背景（墙/地），中位数≈环境温度，所以用
    (median - ta) 当偏移量是合理的一阶修正。
    返回 (标定后的温度矩阵, 偏移量)。
    """
    t = np.asarray(temps, dtype=np.float32)
    med = float(np.median(t))
    off = med - ta
    return t - off, off


def calibrate_to_ta(fr):
    return calibrate(fr.temps, fr.ta)


def make_source(port=None, baud=460800, sim_floor=2):
    """优先用串口，连不上就回落到模拟"""
    if port:
        try:
            src = SerialThermal(port, baud)
            print("[红外] 串口已打开 %s @ %d" % (port, baud))
            return src
        except Exception as e:
            print("[红外] 打开 %s 失败: %s" % (port, e))
    print("[红外] 使用模拟数据源")
    return SimThermal(floor=sim_floor)


# ---------------- 出图 ----------------
_CMAP = [None]


def _colormap(cv2):
    """挑一个当前 OpenCV 支持的色表

    车上装的是 cv2 3.4.2，没有 COLORMAP_INFERNO（新版才有），
    所以按优先级回退，最后一个用数值常量兜底。
    """
    if _CMAP[0] is not None:
        return _CMAP[0]
    for name in ("COLORMAP_INFERNO", "COLORMAP_TURBO", "COLORMAP_JET", "COLORMAP_HOT"):
        if hasattr(cv2, name):
            _CMAP[0] = getattr(cv2, name)
            return _CMAP[0]
    _CMAP[0] = 2      # OpenCV 里 JET 的枚举值
    return _CMAP[0]


# ---- 热成像调色板（自己插值，不依赖 OpenCV 的 colormap）----
# 车上 cv2 3.4.2 既没有 INFERNO 也没有 TURBO，内置 JET 的最高端是暗红，
# 热点会渲染成一个"黑洞"，很难看也不好判读。这里用 RGB 停靠点自己插值：
# 冷(近黑蓝) -> 紫 -> 品红 -> 红 -> 橙 -> 黄 -> 白(最热)
_RGB_STOPS = [
    (0.00, (8, 0, 28)),
    (0.18, (60, 15, 95)),
    (0.38, (130, 25, 140)),
    (0.56, (205, 55, 75)),
    (0.72, (243, 130, 30)),
    (0.86, (250, 210, 60)),
    (1.00, (255, 255, 225)),
]
_LUT = [None]


def _thermal_lut():
    if _LUT[0] is not None:
        return _LUT[0]
    xs = np.array([s[0] for s in _RGB_STOPS], np.float32)
    r = np.array([s[1][0] for s in _RGB_STOPS], np.float32)
    g = np.array([s[1][1] for s in _RGB_STOPS], np.float32)
    b = np.array([s[1][2] for s in _RGB_STOPS], np.float32)
    t = np.linspace(0.0, 1.0, 256, dtype=np.float32)
    lut = np.zeros((256, 3), np.uint8)
    lut[:, 0] = np.interp(t, xs, b).astype(np.uint8)      # B
    lut[:, 1] = np.interp(t, xs, g).astype(np.uint8)      # G
    lut[:, 2] = np.interp(t, xs, r).astype(np.uint8)      # R
    _LUT[0] = lut
    return lut


def _colorize(norm):
    """把 0~1 的温度归一化图映射成 BGR 伪彩（28 行以内极快）"""
    lut = _thermal_lut()
    idx = np.clip(norm * 255.0, 0, 255).astype(np.uint8)
    return lut[idx]


# 成像色阶（摄氏度）
COLOR_MIN = 15.0
COLOR_MAX = 55.0
MIN_SPAN = 6.0          # 自适应色阶最小跨度，太小会把噪声放大成雪花


def _window(a, auto_window=True):
    """决定显示色阶 (lo, hi)

    自适应：以 2%~98% 分位为中心，跨度至少 MIN_SPAN 度。
    常温房间温差只有几度，用固定 [15,55] 会全挤在色阶底部、看起来一片蓝；
    自适应后结构清晰，同时有最小跨度兜底，不会把噪声放成雪花。

    注意：这只影响【显示】。楼层判定用的是绝对温度阈值 TA+thresh，
    与这里的色阶无关，所以显示自适应不会让判定跟着漂。
    """
    if not auto_window:
        return COLOR_MIN, COLOR_MAX
    # 用接近全范围的分位（0.5%~99.5%）：
    # 参考热像仪的色标就是 Min~Max，热区大时才不会被压成一片白，
    # 又能忽略单像素噪点。
    lo = float(np.percentile(a, 0.5))
    hi = float(np.percentile(a, 99.5))
    if hi - lo < MIN_SPAN:
        mid = (lo + hi) / 2.0
        lo, hi = mid - MIN_SPAN / 2.0, mid + MIN_SPAN / 2.0
    return lo, hi


def render(frame, hotspot=None, scale=20, auto_window=True, gray_below=0.45):
    """真热像仪风格出图

    灰度底 + 彩色热区（冷区灰、热区彩，中间平滑过渡），
    Min/Max/Mid 三个十字标记 + 顶部横向色标 + Ta/辐射率标注。
    规则要求的"框选热点"用绿框保留。
    """
    import cv2
    a, _ = calibrate(frame.temps, frame.ta)
    sm = _box3(_box3(a))

    lo, hi = _window(sm, auto_window)
    norm = np.clip((sm - lo) / (hi - lo), 0.0, 1.0)

    color = _colorize(norm)
    # 灰度底给个下限（40），背景不会是死黑，像真热像仪的灰底
    g8 = (40 + norm * 215).astype(np.uint8)
    gray = cv2.cvtColor(g8, cv2.COLOR_GRAY2BGR)

    # 冷区灰、热区彩，中间平滑过渡
    al = np.clip((norm - gray_below) / max(1e-6, 1.0 - gray_below), 0.0, 1.0)
    al = (al ** 0.75)[..., None]
    small = np.clip(gray.astype(np.float32) * (1 - al)
                    + color.astype(np.float32) * al, 0, 255).astype(np.uint8)

    big = cv2.resize(small, (COLS * scale, ROWS * scale),
                     interpolation=cv2.INTER_CUBIC)
    H, W = big.shape[:2]

    # ---- 顶部右侧横向色标 ----
    bw = min(170, W // 3)
    bh = 13
    bx, by = W - bw - 12, 6
    bar = _colorize(np.linspace(1.0, 0.0, bw, dtype=np.float32).reshape(1, bw))
    bar = cv2.resize(bar, (bw, bh), interpolation=cv2.INTER_NEAREST)
    big[by:by + bh, bx:bx + bw] = bar
    cv2.rectangle(big, (bx - 1, by - 1), (bx + bw, by + bh), (70, 70, 70), 1)
    for t, xx in ((hi, bx), ((lo + hi) / 2.0, bx + bw // 2 - 8), (lo, bx + bw - 18)):
        txt = "%.0f" % t
        cv2.putText(big, txt, (xx, by + bh + 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (0, 0, 0), 3)
        cv2.putText(big, txt, (xx, by + bh + 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (235, 235, 235), 1)

    # ---- 极值 / 中心十字 ----
    imax = np.unravel_index(int(np.argmax(sm)), sm.shape)
    imin = np.unravel_index(int(np.argmin(sm)), sm.shape)
    rmid, cmid = ROWS // 2, COLS // 2

    def cross(r, c, col, size, thick):
        x = int(c * scale + scale // 2)
        y = int(r * scale + scale // 2)
        cv2.line(big, (x - size, y), (x + size, y), col, thick)
        cv2.line(big, (x, y - size), (x, y + size), col, thick)

    cross(imin[0], imin[1], (0, 255, 255), 8, 2)
    cross(imax[0], imax[1], (255, 0, 255), 11, 2)
    cross(rmid, cmid, (0, 255, 255), 5, 1)

    # ---- 文字（黑描边，任何底色上都看得清）----
    def put(t, org, col=(255, 255, 255), sc=0.6):
        cv2.putText(big, t, org, cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), 3)
        cv2.putText(big, t, org, cv2.FONT_HERSHEY_SIMPLEX, sc, col, 1)

    put("Min:%.1f C" % float(sm.min()), (12, 56), (0, 255, 255))
    put("Max:%.1f C" % float(sm.max()), (W - 200, 56), (255, 0, 255))
    put("Mid:%.1f C" % float(sm[rmid, cmid]), (W // 2 - 62, H - 28), (0, 255, 255))
    put("Ta:%.1f C" % frame.ta, (W - 158, H - 10), (255, 255, 255), 0.55)
    put("e=0.96", (12, H - 10), (215, 215, 215), 0.55)

    # ---- 规则要求的"框选热点" ----
    if hotspot and hotspot.get("hot"):
        m = hotspot.get("mask")
        if m is not None and m.any():
            rs = np.where(m.any(axis=1))[0]
            cs = np.where(m.any(axis=0))[0]
            r0, r1 = int(rs[0]), int(rs[-1]) + 1
            c0, c1 = int(cs[0]), int(cs[-1]) + 1
        else:
            r0 = max(0, hotspot["row"] - 2)
            r1 = min(ROWS, hotspot["row"] + 3)
            c0 = max(0, hotspot["col"] - 4)
            c1 = min(COLS, hotspot["col"] + 5)
        cv2.rectangle(big, (c0 * scale, r0 * scale), (c1 * scale, r1 * scale),
                      (0, 255, 0), 2)

    return big
