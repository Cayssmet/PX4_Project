#!/usr/bin/env python
"""
从赛题场地图里提取街区（白色圆角矩形）、起降点（黑）、停车点（红）的
实际坐标，输出成 C 代码能直接用的 dm 坐标。

做法：
  1. 找场地外框（粗黑线），用它把像素坐标换算成场地坐标（0..48, 0..40）
  2. 在框内找接近纯白的连通块 -> 街区
  3. 找纯黑块、纯红块 -> 起降点、停车点

用法：
    python tools/extract_map.py <场地图.png>
"""

import sys
from collections import deque

import numpy as np
from PIL import Image

FIELD_W_DM = 48.0
FIELD_H_DM = 40.0


def _longest_run(mask1d):
    best = cur = 0
    for v in mask1d:
        cur = cur + 1 if v else 0
        if cur > best:
            best = cur
    return best


def find_frame(rgb):
    """找场地外框的像素范围 (x0, x1, y0, y1)

    外框是四条长直线。判据是「这一行/列存在一段足够长的连续暗像素」，
    比统计整行暗像素总数稳——外框线可能不是纯黑（本图左边线灰度只有 94）。
    """
    dark = (rgb[:, :, 0] < 115) & (rgb[:, :, 1] < 115) & (rgb[:, :, 2] < 115)
    h, w = dark.shape

    rows = [y for y in range(h) if _longest_run(dark[y]) > w * 0.75]
    cols = [x for x in range(w) if _longest_run(dark[:, x]) > h * 0.70]

    if len(rows) < 2 or len(cols) < 2:
        raise SystemExit("没找到场地外框，检查输入图片")

    return int(min(cols)), int(max(cols)), int(min(rows)), int(max(rows))


def to_dm(px, py, frame):
    """像素坐标 -> 场地坐标（dm，左下角为原点，y 向上）"""
    x0, x1, y0, y1 = frame
    x = (px - x0) / float(x1 - x0) * FIELD_W_DM
    y = (y1 - py) / float(y1 - y0) * FIELD_H_DM       # 图像 y 向下，场地 y 向上
    return x, y


def components(mask, min_area):
    """四连通分量，返回 [(bbox, area), ...]"""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    out = []

    for sy in range(h):
        for sx in range(w):
            if not mask[sy, sx] or seen[sy, sx]:
                continue

            q = deque([(sy, sx)])
            seen[sy, sx] = True
            x_min = x_max = sx
            y_min = y_max = sy
            area = 0

            while q:
                y, x = q.popleft()
                area += 1
                if x < x_min: x_min = x
                if x > x_max: x_max = x
                if y < y_min: y_min = y
                if y > y_max: y_max = y

                for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((ny, nx))

            if area >= min_area:
                out.append(((x_min, x_max, y_min, y_max), area))

    return out


def main():
    if len(sys.argv) < 2:
        raise SystemExit("用法: python tools/extract_map.py <场地图.png>")

    img = Image.open(sys.argv[1]).convert("RGB")
    rgb = np.asarray(img)
    h, w, _ = rgb.shape

    frame = find_frame(rgb)
    print("场地外框像素范围:", frame)

    # 只在框内分析
    x0, x1, y0, y1 = frame
    inner = rgb[y0 + 2:y1 - 1, x0 + 2:x1 - 1]
    ih, iw, _ = inner.shape

    r = inner[:, :, 0].astype(int)
    g = inner[:, :, 1].astype(int)
    b = inner[:, :, 2].astype(int)

    # 街区：接近纯白
    white = (r > 245) & (g > 245) & (b > 245)
    # 起降点：接近纯黑
    black = (r < 60) & (g < 60) & (b < 60)
    # 停车点：接近纯红
    red = (r > 150) & (g < 90) & (b < 90)

    def report(name, mask, min_area, limit=None):
        comps = components(mask, min_area)
        comps.sort(key=lambda c: -c[1])
        if limit:
            comps = comps[:limit]
        print("\n=== %s（%d 个）===" % (name, len(comps)))
        result = []
        for (bbox, area) in comps:
            bx0, bx1, by0, by1 = bbox
            # 恢复到整图坐标
            gx0, gx1 = bx0 + x0 + 2, bx1 + x0 + 2
            gy0, gy1 = by0 + y0 + 2, by1 + y0 + 2
            # 左上角和右下角换算成场地坐标
            xa, yb = to_dm(gx0, gy1, frame)      # 左下
            xb, yt = to_dm(gx1, gy0, frame)      # 右上
            print("  x %.2f~%.2f  y %.2f~%.2f   宽 %.2f 高 %.2f   (像素面积 %d)"
                  % (xa, xb, yb, yt, xb - xa, yt - yb, area))
            result.append((xa, yb, xb, yt))
        return result

    blocks = report("街区（白）", white, int(iw * ih * 0.01), limit=12)
    report("起降点（黑）", black, int(iw * ih * 0.004), limit=4)
    report("停车点（红）", red, int(iw * ih * 0.004), limit=4)

    print("\n/* ---- 自动生成的街区列表（单位 dm，左下/右上角）---- */")
    for i, (xa, yb, xb, yt) in enumerate(sorted(blocks, key=lambda t: (t[1], t[0]))):
        print("    { %.1ff, %.1ff, %.1ff, %.1ff },   /* 街区 %d */"
              % (xa, yb, xb, yt, i))


if __name__ == "__main__":
    main()
