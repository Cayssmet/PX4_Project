#!/usr/bin/env python
"""
路径规划仿真验证（与 firmware 里 nav_map.c / nav.c 同一套算法）。

用途：
  1. 验证「膨胀后地图」是否还留有通路
  2. 验证 A* + 拉直后的航点是否合法
  3. 输出航线图 PNG（赛题要求展示规划航线图）

用法：
    python tools/sim_nav.py
"""

import math
import os
from collections import deque

import numpy as np
from PIL import Image, ImageDraw

# ---- 场地与车体参数（与 car_board.h 保持一致）----
FIELD_W = 48.0
FIELD_H = 40.0
BODY_L_MM = 350.0
BODY_W_MM = 250.0

START_X, START_Y = 13.0, 5.0

BLOCKS = [
    (6, 11, 14, 20),
    (20, 11, 31, 20),
    (37, 5, 45, 20),
    (6, 26, 17, 35),
    (23, 26, 31, 35),
    (37, 26, 45, 35),
]

HALF_W = BODY_W_MM / 200.0      # mm -> dm 的一半
HALF_L = BODY_L_MM / 200.0
INFLATE = math.hypot(HALF_W, HALF_L) + 0.1

NX, NY = 49, 41


def point_free(x, y):
    if x < INFLATE or x > FIELD_W - INFLATE:
        return False
    if y < INFLATE or y > FIELD_H - INFLATE:
        return False
    for (x0, y0, x1, y1) in BLOCKS:
        if x0 - INFLATE <= x <= x1 + INFLATE and y0 - INFLATE <= y <= y1 + INFLATE:
            return False
    return True


def segment_free(x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    ln = math.hypot(dx, dy)
    if ln < 1e-4:
        return point_free(x0, y0)
    steps = int(ln / 0.2) + 1
    for i in range(steps + 1):
        t = i / steps
        if not point_free(x0 + dx * t, y0 + dy * t):
            return False
    return True


def astar(si, sj, gi, gj):
    if not point_free(si, sj) or not point_free(gi, gj):
        return None

    def h(i, j):
        dx, dy = abs(gi - i), abs(gj - j)
        return (max(dx, dy) - min(dx, dy)) + math.sqrt(2) * min(dx, dy)

    open_set = {(si, sj)}
    g = {(si, sj): 0.0}
    f = {(si, sj): h(si, sj)}
    parent = {}

    while open_set:
        cur = min(open_set, key=lambda n: f[n])
        if cur == (gi, gj):
            break
        open_set.remove(cur)

        ci, cj = cur
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < NX and 0 <= nj < NY):
                    continue
                if not point_free(ni, nj):
                    continue
                if di and dj and (not point_free(ci + di, cj) or not point_free(ci, cj + dj)):
                    continue
                ng = g[cur] + (math.sqrt(2) if di and dj else 1.0)
                if ng < g.get((ni, nj), 1e30) - 1e-9:
                    g[(ni, nj)] = ng
                    f[(ni, nj)] = ng + h(ni, nj)
                    parent[(ni, nj)] = cur
                    open_set.add((ni, nj))

    if (gi, gj) not in parent and (gi, gj) != (si, sj):
        return None

    path = [(gi, gj)]
    while path[-1] != (si, sj):
        path.append(parent[path[-1]])
    return list(reversed(path))


def simplify(path):
    if not path:
        return []
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        best = i + 1
        for j in range(len(path) - 1, i, -1):
            if segment_free(path[i][0], path[i][1], path[j][0], path[j][1]):
                best = j
                break
        out.append(path[best])
        i = best
    return out


def nearest_free(i, j):
    """连续坐标取整后可能落进膨胀区，往外找最近的空闲节点"""
    i = max(0, min(NX - 1, i))
    j = max(0, min(NY - 1, j))
    if point_free(i, j):
        return i, j
    for r in range(1, 9):
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if abs(di) != r and abs(dj) != r:
                    continue
                if 0 <= i + di < NX and 0 <= j + dj < NY and point_free(i + di, j + dj):
                    return i + di, j + dj
    return None, None


def plan(x0, y0, x1, y1):
    si, sj = nearest_free(int(round(x0)), int(round(y0)))
    gi, gj = nearest_free(int(round(x1)), int(round(y1)))
    if si is None or gi is None:
        return None
    raw = astar(si, sj, gi, gj)
    if not raw:
        return None
    wps = simplify(raw)
    # 补精确终点
    lx, ly = wps[-1]
    if segment_free(lx, ly, x1, y1):
        wps.append((x1, y1))
    return wps


def path_len(wps):
    return sum(math.hypot(wps[i][0] - wps[i - 1][0], wps[i][1] - wps[i - 1][1])
               for i in range(1, len(wps)))


def approach_point(fire, pose):
    """绕火源一圈找最近的合法停车点，返回 (点, 到火源距离)"""
    best = None
    for d in range(32):
        ang = d * 360.0 / 32
        for r10 in range(1, 81):
            r = r10 * 0.1
            px = fire[0] + r * math.cos(math.radians(ang))
            py = fire[1] + r * math.sin(math.radians(ang))
            if not point_free(px, py):
                continue
            if best is None or r < best[2]:
                best = ((px, py), r, r)
            break
    return best


def draw(fname, routes, fires):
    SC = 14
    img = Image.new("RGB", (int(FIELD_W * SC) + 40, int(FIELD_H * SC) + 40), "white")
    dr = ImageDraw.Draw(img)

    def P(x, y):
        return (20 + x * SC, 20 + (FIELD_H - y) * SC)

    # 场边
    dr.rectangle([P(0, FIELD_H), P(FIELD_W, 0)], outline="black", width=2)

    # 街区
    for (x0, y0, x1, y1) in BLOCKS:
        dr.rectangle([P(x0, y1), P(x1, y0)], fill=(250, 250, 250), outline="black", width=2)

    # 膨胀区（虚线感：浅色填充）
    for (x0, y0, x1, y1) in BLOCKS:
        dr.rectangle([P(x0 - INFLATE, y1 + INFLATE), P(x1 + INFLATE, y0 - INFLATE)],
                     outline=(200, 200, 200))

    # 起点
    sx, sy = P(START_X, START_Y)
    dr.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill="blue")

    # 火源
    for (fx, fy) in fires:
        cx, cy = P(fx, fy)
        dr.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill="red")

    colors = ["green", "orange", "purple", "brown", "magenta"]
    for k, wps in enumerate(routes):
        pts = [P(x, y) for (x, y) in wps]
        if len(pts) > 1:
            dr.line(pts, fill=colors[k % len(colors)], width=3)
        for (px, py) in pts:
            dr.ellipse([px - 3, py - 3, px + 3, py + 3], fill=colors[k % len(colors)])

    img.save(fname)
    return fname


def main():
    print("=" * 62)
    print(" 路径规划仿真（与固件同一套算法）")
    print("=" * 62)
    print(" 场地 %.0f x %.0f dm，车体 %.0f x %.0f mm"
          % (FIELD_W, FIELD_H, BODY_L_MM, BODY_W_MM))
    print(" 膨胀半径 %.3f dm（外接圆 %.3f + 余量 0.1）"
          % (INFLATE, INFLATE - 0.1))

    free_cnt = sum(1 for i in range(NX) for j in range(NY) if point_free(i, j))
    print(" 可通行网格：%d / %d (%.0f%%)" % (free_cnt, NX * NY, 100.0 * free_cnt / (NX * NY)))
    print(" 起点 (%.1f, %.1f) 可停：%s" % (START_X, START_Y, point_free(START_X, START_Y)))
    print("-" * 62)

    # 火源候选（每个街区靠边的位置）
    fires = [
        (10.0, 12.0),      # 街区1 靠下边
        (25.5, 12.0),      # 街区2 靠下边
        (41.0, 6.5),       # 街区3 靠下边
        (11.0, 34.0),      # 街区4 靠上边
        (27.0, 34.0),      # 街区5 靠上边
        (41.0, 27.0),      # 街区6 靠下边
    ]

    routes = []
    pose = (START_X, START_Y)

    for (fx, fy) in fires:
        ap = approach_point((fx, fy), pose)
        if ap is None:
            print(" 火源 (%4.1f,%4.1f)：找不到停车点  <<< 失败" % (fx, fy))
            continue

        (px, py), dist, _ = ap
        wps = plan(pose[0], pose[1], px, py)
        if not wps:
            print(" 火源 (%4.1f,%4.1f)：停车点 (%.1f,%.1f) 不可达  <<< 失败"
                  % (fx, fy, px, py))
            continue

        ok = all(segment_free(wps[i - 1][0], wps[i - 1][1], wps[i][0], wps[i][1])
                 for i in range(1, len(wps)))
        flag = "OK " if (ok and dist <= 5.0) else "!! "
        print(" %s火源 (%4.1f,%4.1f) -> 停车 (%.2f,%.2f)  距火源 %.2f dm  航点 %d  路径 %.1f dm"
              % (flag, fx, fy, px, py, dist, len(wps), path_len(wps)))
        routes.append(wps)
        pose = (px, py)

    # 回家
    home = plan(pose[0], pose[1], START_X, START_Y)
    if home:
        print(" 返回起点：%d 个航点，路径 %.1f dm" % (len(home), path_len(home)))
        routes.append(home)

    out = os.path.join(os.path.dirname(__file__), "..", "logs", "nav_route.png")
    out = os.path.abspath(out)
    draw(out, routes, fires)
    print("-" * 62)
    print(" 航线图已保存: %s" % out)


if __name__ == "__main__":
    main()
