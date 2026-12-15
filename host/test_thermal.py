# -*- coding: utf-8 -*-
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import thermal as T

# 1. 帧长度与往返
f = T.build_frame(np.full((24, 32), 25.0), 24.0)
assert len(f) == T.FRAME_LEN == 782, len(f)
fr = T.parse_frame(f)
assert fr is not None and abs(fr.ta - 24.0) < 0.01
print("[OK] 帧长 782，打包/解析往返正常")

# 2. CRC 错误要被拒
bad = bytearray(f); bad[100] ^= 0xFF
assert T.parse_frame(bytes(bad)) is None
print("[OK] CRC 损坏的帧被拒绝")

# 3. 量化精度
q = T.temp_to_q(36.5)
assert abs(T.q_to_temp(q) - 36.5) <= 0.26
print("[OK] 量化误差 <= 0.25C")

# 4. 标定：画面中位数应被对齐到 TA（绝对温度）
raw = np.full((24, 32), 18.0, np.float32)   # 模拟克隆模块整体偏低 7 度
c, off = T.calibrate(raw, 25.0)
assert abs(off - (-7.0)) < 0.2, off
assert abs(float(np.median(c)) - 25.0) < 0.2
print("[OK] 标定：中位数对齐到 TA（偏移 %+.1f）" % off)

# 5. 四个楼层（异常楼层比其他高 20 度，用真实差值）
for fl in (1, 2, 3, 4):
    sim = T.SimThermal(ta=24.0, floor=fl, delta=20.0)
    fr = sim.read_frame()
    got, hs = T.pick_floor(fr.temps, fr.ta)   # 用默认 thresh=10
    print("    楼层%d -> 热点 row=%2d col=%2d tmax=%.1f 判出=%s" % (fl, hs["row"], hs["col"], hs["tmax"], got))
    assert got == fl, "楼层 %d 判成了 %s" % (fl, got)
print("[OK] 四个楼层全部判对（+20 度差值）")

# 6. 没有热点时返回 None
cold = np.full((24, 32), 25.0) + np.random.normal(0, 0.1, (24, 32))
fl, hs = T.pick_floor(cold, 25.0)
assert fl is None and hs["hot"] is False
print("[OK] 无热点返回 None")

# 7. 单像素噪点不判热点
spike = np.full((24, 32), 25.0, np.float32)
spike[3, 3] = 50.0
fl, hs = T.pick_floor(spike, 25.0)
assert hs["hot"] is False, "单像素噪点被当成热点了"
print("[OK] 单像素噪点被双重平滑压掉")

# 8. 绝对阈值：+15 度应检出，+5 度不应检出（阈值 10）
def block_at(delta):
    a = np.full((24, 32), 25.0, np.float32)
    a[10:14, 14:20] += delta
    return a
fl_hot, hs_hot = T.pick_floor(block_at(15.0), 25.0)
assert hs_hot["hot"] is True and fl_hot is not None
fl_cool, hs_cool = T.pick_floor(block_at(5.0), 25.0)
assert hs_cool["hot"] is False and fl_cool is None
print("[OK] 绝对阈值：+15 度检出，+5 度不检出")

print("\n全部通过")
