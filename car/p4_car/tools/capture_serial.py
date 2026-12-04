#!/usr/bin/env python
"""
把串口数据保存到工作区，避免屏幕上滚丢。

用法（在工程根目录 D:\\ESP32 code\\fire 下执行）：

    python tools\\capture_serial.py -p COM15
    python tools\\capture_serial.py -p COM15 -o logs\\run1.csv

停止：Ctrl+C。文件会正常收尾（flush + 关闭）。

输出格式：原始一行一条，不做任何加工，VOFA+ 能直接读，分析脚本也能直接读。
"""

import argparse
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial：pip install pyserial")


def main():
    ap = argparse.ArgumentParser(description="抓取串口数据保存到工作区")
    ap.add_argument("-p", "--port", required=True, help="串口，如 COM15")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-o", "--out", default=None,
                    help="输出文件，默认 logs\\串口_时间戳.csv")
    ap.add_argument("-d", "--duration", type=float, default=0,
                    help="抓多少秒后自动停止（0 = 一直抓到 Ctrl+C）")
    ap.add_argument("-r", "--reset", action="store_true",
                    help="抓取前先复位板子，保证从头开始抓（不会漏掉测试开头）")
    args = ap.parse_args()

    if args.out is None:
        os.makedirs("logs", exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        args.out = os.path.join("logs", "serial_%s.csv" % stamp)

    outdir = os.path.dirname(args.out)
    if outdir:
        os.makedirs(outdir, exist_ok=True)

    raw_path = args.out + ".raw.log"      # 所有原始行，抓不到数据时用来查原因

    print("打开 %s @ %d，写入 %s" % (args.port, args.baud, args.out))
    print("Ctrl+C 停止")

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except Exception as e:
        print()
        print("!! 打不开串口 %s：%s" % (args.port, e))
        print("   ① 串口被占用：关掉 idf.py monitor / VOFA+ / 串口助手")
        print("   ② 串口号不对：设备管理器里看「USB 串行设备 (COMx)」")
        print("   ③ 板子没插好或线是纯充电线（没有数据线芯）")
        sys.exit(1)

    n_lines = 0
    n_bad = 0

    with ser, \
            open(args.out, "w", encoding="utf-8", newline="") as f, \
            open(raw_path, "w", encoding="utf-8", errors="replace") as rawf:

        if args.reset:
            print("复位板子，等它重新启动...")
            ser.dtr = False
            ser.rts = True
            time.sleep(0.1)
            ser.rts = False
            time.sleep(0.1)
            ser.reset_input_buffer()
            # 启动 + 倒计时 + 标定大约要 5 秒，这段时间的日志会进 raw.log
            print("  已复位，等待板子进入测试模式（约 5 秒）...")
            time.sleep(5.0)
            ser.reset_input_buffer()

        t0 = time.time()
        deadline = (t0 + args.duration) if args.duration > 0 else None
        try:
            while True:
                if deadline is not None and time.time() >= deadline:
                    break

                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                # 原始行全部留存（含启动日志 / 报错），便于事后排查
                rawf.write("[%7.2fs] %s\n" % (time.time() - t0, line))
                rawf.flush()

                # 操作提示（>>> 开头）直接显示在终端，不让它被当日志埋掉
                if ">>>" in line or "★" in line or "■" in line:
                    msg = line.split(") ", 1)[-1] if ") " in line else line
                    print("\n" + "=" * 60)
                    print("  " + msg.strip())
                    print("=" * 60, flush=True)
                    continue

                # 只保留像数据帧的行
                if line[0].isdigit() or line[0] == "-":
                    f.write(line + "\n")
                    n_lines += 1
                else:
                    n_bad += 1

                if n_lines % 500 == 0 and n_lines:
                    el = time.time() - t0
                    print("  已收 %d 帧 / %.1f s (%.0f 帧/秒)，跳过非数据行 %d"
                          % (n_lines, el, n_lines / el, n_bad))
        except KeyboardInterrupt:
            pass
        finally:
            f.flush()
            rawf.flush()

    print("结束：共 %d 帧 -> %s" % (n_lines, args.out))
    print("      原始输出 -> %s" % raw_path)

    if n_lines == 0:
        print()
        print("!! 一帧数据都没收到。可能的原因：")
        print("   ① 串口被占用（idf.py monitor / VOFA+ / 串口助手）-> 先关掉")
        print("   ② 板子没进入测试模式（模式开关没改 / 没重新烧录）")
        print("   ③ 板子启动时报错（比如 MPU6050 初始化失败）")
        print("   看 %s 的最后几行就知道具体原因：" % raw_path)
        try:
            with open(raw_path, "r", encoding="utf-8", errors="replace") as rf:
                tail = rf.readlines()[-15:]
            for t in tail:
                print("   | " + t.rstrip())
        except OSError:
            pass


if __name__ == "__main__":
    main()
