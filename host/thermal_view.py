#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""热成像 + 相机 左右分屏（浏览器看）

左：相机实时画面
右：MLX90640 热成像（伪彩色）+ 环境温度 / 峰值温度 / 热点位置 / 判定楼层

用法（不需要启动导航，相机和红外由本脚本独占）：
    python3 thermal_view.py                    # 默认
    python3 thermal_view.py --port 8091
    python3 thermal_view.py --sim              # 没接红外时看流程
    python3 thermal_view.py --no-cam           # 只看热成像

注意：
    * 相机是独占的 —— auto_nav3 在跑时本脚本打不开相机
    * 红外串口也是独占的 —— auto_nav3 在跑时本脚本读不到红外
    * 所以：测热成像时先 bash ~/run_all.sh --stop
"""
from __future__ import print_function

import argparse
import os
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thermal

BOUND = "frame"
LOCK = threading.Lock()
STATE = {"jpg": None, "n": 0, "t": 0.0, "err": ""}
PANEL_H = 480


def put(img, text, org, color=(0, 255, 255), scale=0.7, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                color, thick, cv2.LINE_AA)


def open_camera(idx=4, w=1280, h=720):
    for i in [idx] + [x for x in (4, 0, 2, 6) if x != idx]:
        cap = cv2.VideoCapture(i)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, f = cap.read()
        if ok and f is not None:
            print("[相机] /dev/video%d  %dx%d" % (i, f.shape[1], f.shape[0]))
            return cap
        cap.release()
    return None


def make_panel_cam(frame):
    if frame is None:
        img = np.full((PANEL_H, PANEL_H, 3), 30, np.uint8)
        put(img, "NO CAMERA", (60, PANEL_H // 2), (0, 0, 255))
        return img
    h, w = frame.shape[:2]
    s = PANEL_H / float(h)
    img = cv2.resize(frame, (int(w * s), PANEL_H))
    put(img, time.strftime("%H:%M:%S"), (8, 24), (0, 255, 0), 0.6, 1)
    return img


def make_panel_thermal(fr, thresh):
    if fr is None:
        img = np.full((PANEL_H, PANEL_H, 3), 30, np.uint8)
        put(img, "NO MLX90640", (40, PANEL_H // 2), (0, 0, 255))
        return img, None, None
    if not getattr(fr, "valid", True):
        # 固件发来的是占位帧：I2C 没读到传感器
        img = np.full((PANEL_H, PANEL_H, 3), 20, np.uint8)
        put(img, "NO SENSOR DATA", (30, PANEL_H // 2 - 30), (0, 0, 255), 1.0, 3)
        put(img, "valid=0 (I2C 没读通)", (30, PANEL_H // 2 + 20),
            (0, 200, 255), 0.7, 2)
        put(img, "check MLX cable / 3.3V", (30, PANEL_H // 2 + 60),
            (200, 200, 200), 0.6, 1)
        return img, None, None
    floor, hs = thermal.pick_floor(fr.temps, fr.ta, thresh=thresh)
    try:
        img = thermal.render(fr, hotspot=hs, scale=20)
    except Exception:
        img = np.full((PANEL_H, PANEL_H, 3), 30, np.uint8)
    if img.shape[0] != PANEL_H:
        s = PANEL_H / float(img.shape[0])
        img = cv2.resize(img, (int(img.shape[1] * s), PANEL_H))
    # thermal.render 已经画了 Max/Min/Mid/Ta，这里只补它没有的
    put(img, "dT %.1f C" % (hs["tpeak_smooth"] - fr.ta), (8, 100),
        (0, 255, 255), 0.7, 2)
    put(img, "row %d col %d" % (hs["row"], hs["col"]), (8, 128),
        (220, 220, 220), 0.55, 1)
    lab = ("FLOOR %d" % floor) if floor else "no hotspot"
    # 放右上角，避开 render 自带的底部标尺文字
    tw = cv2.getTextSize(lab, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)[0][0]
    put(img, lab, (max(8, img.shape[1] - tw - 14), 40),
        (0, 0, 255) if floor else (180, 180, 180), 0.9, 2)
    return img, floor, hs


def grab_worker(args):
    cam = None
    if not args.no_cam:
        cam = open_camera(args.device, args.cam_width, args.cam_height)
    if args.sim:
        src = thermal.SimThermal(floor=args.sim_floor)
        print("[红外] 模拟数据（仅调试用）")
    else:
        # 注意：是 --mlx（串口）不是 --port（网页端口）
        # 串口打不开就直接退出，绝不静默回退到模拟数据
        try:
            src = thermal.SerialThermal(args.mlx, args.baud)
            print("[红外] 串口已打开 %s @ %d" % (args.mlx, args.baud))
        except Exception as e:
            print("[红外] 打不开 %s : %s" % (args.mlx, e))
            print("       先确认: ls -l /dev/mlx90640")
            print("       调试想看流程可加 --sim（那才是模拟值）")
            os._exit(2)
    print("[红外] 数据源:", type(src).__name__)

    while True:
        t0 = time.time()
        frame = None
        if cam is not None:
            ok, f = cam.read()
            if ok:
                frame = f
        try:
            # 串口源和模拟源签名不同，统一用无参调用
            fr = src.read_frame()
        except Exception as e:
            fr = None
            STATE["err"] = str(e)
        left = make_panel_cam(frame)
        right, floor, hs = make_panel_thermal(fr, args.thresh)
        h = min(left.shape[0], right.shape[0])
        combo = np.hstack([left[:h], right[:h]])
        ok, buf = cv2.imencode(".jpg", combo,
                               [int(cv2.IMWRITE_JPEG_QUALITY), args.quality])
        if ok:
            with LOCK:
                STATE["jpg"] = buf.tobytes()
                STATE["n"] += 1
                STATE["t"] = time.time()
        if fr is not None:
            if hs is not None:
                print("%s  Ta=%5.1f  Peak=%5.1f  dT=%5.1f  row=%2d col=%2d  %s" % (
                    time.strftime("%H:%M:%S"), fr.ta, hs["tpeak_smooth"],
                    hs["tpeak_smooth"] - fr.ta, hs["row"], hs["col"],
                    ("%d楼" % floor) if floor else "无热点"))
            else:
                # 无效帧（传感器读失败，全 25.0 占位值）——不要在这里崩掉
                print("%s  无效帧 flags=%d valid=%s  Ta=%5.1f  (传感器数据无效)" % (
                    time.strftime("%H:%M:%S"),
                    getattr(fr, "flags", -1), getattr(fr, "valid", False), fr.ta))
        dt = time.time() - t0
        if dt < args.interval:
            time.sleep(args.interval - dt)


def serve(port):
    try:
        from http.server import BaseHTTPRequestHandler, HTTPServer
        from socketserver import ThreadingMixIn

        class TS(ThreadingMixIn, HTTPServer):
            daemon_threads = True
            allow_reuse_address = True
    except ImportError:
        from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
        TS = HTTPServer

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def do_GET(self):
            p = self.path.split("?")[0]
            if p in ("/", "/stream"):
                self.send_response(200)
                self.send_header("Content-Type",
                                 "multipart/x-mixed-replace; boundary=%s" % BOUND)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                try:
                    while True:
                        with LOCK:
                            jpg, n = STATE["jpg"], STATE["n"]
                        if jpg is None or n == last:
                            time.sleep(0.04)
                            continue
                        last = n
                        self.wfile.write(("--%s\r\n" % BOUND).encode())
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(("Content-Length: %d\r\n\r\n"
                                          % len(jpg)).encode())
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
                        time.sleep(0.03)
                except Exception:
                    return
            elif p == "/snap":
                with LOCK:
                    jpg = STATE["jpg"]
                if not jpg:
                    self.send_error(503)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
            else:
                self.send_error(404)

    import socket
    ips = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None):
            ip = info[4][0]
            if "." in ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    print("=" * 60)
    print("左：相机   右：热成像")
    for ip in ips:
        print("   http://%s:%d/" % (ip, port))
    print("=" * 60)
    TS(("0.0.0.0", port), H).serve_forever()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--device", type=int, default=4)
    ap.add_argument("--cam-width", type=int, default=1280)
    ap.add_argument("--cam-height", type=int, default=720)
    ap.add_argument("--mlx", default="/dev/mlx90640", help="红外串口")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--thresh", type=float, default=10.0)
    ap.add_argument("--interval", type=float, default=0.15)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--sim", action="store_true", help="红外用模拟数据")
    ap.add_argument("--sim-floor", type=int, default=2)
    ap.add_argument("--no-cam", action="store_true", help="不打开相机")
    a = ap.parse_args()

    t = threading.Thread(target=grab_worker, args=(a,), daemon=True)
    t.start()
    serve(a.port)
    return 0


if __name__ == "__main__":
    sys.exit(main())
