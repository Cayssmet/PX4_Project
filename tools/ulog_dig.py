#!/usr/bin/env python3
"""ulog_dig.py -- 快速盘点 PX4 .ulg 日志内容。

用法:
  python ulog_dig.py <file.ulg>                # 列出所有 topic 与消息数
  python ulog_dig.py <file.ulg> --topic NAME   # 打印该 topic 的所有字段范围
  python ulog_dig.py <file.ulg> --find KEY      # 模糊匹配 topic 名
"""
import argparse
import sys

import numpy as np
from pyulog import ULog


def fmt(v):
    if isinstance(v, np.ndarray):
        if v.dtype.kind == "f":
            return f"min={np.nanmin(v):.4g} max={np.nanmax(v):.4g} mean={np.nanmean(v):.4g}"
        return f"min={v.min()} max={v.max()}"
    return str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--topic")
    ap.add_argument("--find")
    args = ap.parse_args()

    ulog = ULog(args.file)
    print(f"[文件] {args.file}")
    print(f"[时长] {ulog.start_timestamp/1e6:.3f} .. {ulog.last_timestamp/1e6:.3f} s "
          f"(总 {ulog.last_timestamp/1e6 - ulog.start_timestamp/1e6:.1f} s)")

    if args.find:
        key = args.find.lower()
        for d in ulog.data_list:
            if key in d.name.lower():
                print(f"  {d.name:55s} multi_id={d.multi_id} n={len(d.data['timestamp'])}")
        return

    if args.topic:
        for d in ulog.data_list:
            if d.name == args.topic:
                print(f"=== {d.name} multi_id={d.multi_id} n={len(d.data['timestamp'])} ===")
                for k in sorted(d.data.keys()):
                    print(f"  {k:28s} {fmt(d.data[k])}")
        return

    for d in sorted(ulog.data_list, key=lambda x: x.name):
        n = len(d.data["timestamp"])
        print(f"  {d.name:55s} multi_id={d.multi_id} n={n}")


if __name__ == "__main__":
    sys.exit(main())
