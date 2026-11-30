#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按固件 arm_ik.h（web5 版，舵机角空间）算测试点位。

用法:
    python ik_points.py            # 打印候选点表
    python ik_points.py x y z      # 算单个点
"""
import math
import sys

# ---- 与 arm_ik.h 的 ARM_GEOM_PRESET 1 完全一致（单位 cm）----
# 仿真页 arm5dof_fixed.html 的输入框默认值：85.98 / 104.91 / 145.0 / 177.70 mm
D1, A1, A2, A3 = 8.598, 10.491, 14.500, 17.770
JMIN, JMAX = 10.0, 170.0
PHI_MIN, PHI_MAX, PHI_STEP = -240.0, 240.0, 1.0
PAD, RHO_MIN, TOL = 0.05, 1.5, 0.5
CLAMP_TOL = 10.0


def over(servo):
    if servo < JMIN:
        return JMIN - servo
    if servo > JMAX:
        return servo - JMAX
    return 0.0


def fk(t1, t2, t3, t4):
    yaw = math.radians(t1 - 90.0)
    d2 = math.radians(t2 - 90.0)
    d3 = math.radians(t3 - 90.0)
    d4 = math.radians(t4 - 90.0)
    a23 = d2 + d3
    a234 = a23 + d4
    R = A1 * math.sin(d2) + A2 * math.sin(a23) + A3 * math.sin(a234)
    Z = D1 + A1 * math.cos(d2) + A2 * math.cos(a23) + A3 * math.cos(a234)
    return R * math.cos(yaw), R * math.sin(yaw), Z


def solve(x, y, z, tool_deg=0.0, auto=False):
    """返回 (ok, (t1,t2,t3,t4), err_cm, clamp_deg)"""
    if z < 0:
        return False, None, 0.0, 0.0
    rho = math.hypot(x, y)
    if rho < RHO_MIN:
        return False, None, 0.0, 0.0

    yaw = math.degrees(math.atan2(y, x)) + 90.0
    while yaw > 180.0:
        yaw -= 360.0
    while yaw < -180.0:
        yaw += 360.0

    phi_want = 90.0 - tool_deg
    yaw_flip = yaw - 180.0 if yaw > 0 else yaw + 180.0

    best = None  # (key, t1..t4, phi)
    for branch in (0, 1):
        b_servo = yaw if branch == 0 else yaw_flip
        r_sign = rho if branch == 0 else -rho
        phi = PHI_MIN
        while phi <= PHI_MAX + 0.001:
            p = math.radians(phi)
            wr = r_sign - A3 * math.sin(p)
            h = (z - A3 * math.cos(p)) - D1
            d = math.hypot(wr, h)
            phi += PHI_STEP
            if d > A1 + A2 - PAD or d < abs(A1 - A2) + PAD:
                continue
            d2s = d * d
            cb = (d2s - A1 * A1 - A2 * A2) / (2 * A1 * A2)
            bend = math.degrees(math.acos(max(-1.0, min(1.0, cb))))
            cbeta = (A1 * A1 + d2s - A2 * A2) / (2 * A1 * d)
            beta = math.degrees(math.acos(max(-1.0, min(1.0, cbeta))))
            alpha = math.degrees(math.atan2(wr, h))
            for k in (0, 1):
                dd2 = alpha - beta if k == 0 else alpha + beta
                dd3 = bend if k == 0 else -bend
                t1, t2, t3 = b_servo, 90.0 + dd2, 90.0 + dd3
                t4 = 90.0 + phi - dd2 - dd3
                viol = over(t1) + over(t2) + over(t3) + over(t4)
                dev = abs(t4 - 90.0) if auto else abs(phi - phi_want)
                key = viol * 100.0 + dev
                if best is None or key < best[0]:
                    best = (key, (t1, t2, t3, t4), phi)

    if best is None:
        return False, None, 0.0, 0.0

    t = best[1]
    clamp = max(over(v) for v in t)
    if clamp > CLAMP_TOL:
        return False, t, 0.0, clamp

    fx, fy, fz = fk(*t)
    err = math.sqrt((fx - x) ** 2 + (fy - y) ** 2 + (fz - z) ** 2)
    return err <= TOL, t, err, clamp


def show(x, y, z, note=""):
    ok, t, err, clamp = solve(x, y, z)
    if ok:
        r = [int(round(v)) for v in t]
        print(f"  ({x:>5.1f},{y:>5.1f},{z:>5.1f})  P,{r[0]},{r[1]},{r[2]},{r[3]},90,25"
              f"   误差 {err:.2f}cm  {note}")
    elif t:
        print(f"  ({x:>5.1f},{y:>5.1f},{z:>5.1f})  到不了（差 {err:.2f}cm / 限位 {clamp:.0f}°）  {note}")
    else:
        print(f"  ({x:>5.1f},{y:>5.1f},{z:>5.1f})  不可达  {note}")
    return ok


def main():
    if len(sys.argv) == 4:
        x, y, z = (float(v) for v in sys.argv[1:4])
        ok, t, err, clamp = solve(x, y, z)
        if ok:
            r = [int(round(v)) for v in t]
            print(f"P,{r[0]},{r[1]},{r[2]},{r[3]},90,25   (误差 {err:.3f}cm)")
        else:
            print(f"不可达: 误差 {err:.2f}cm, 越限 {clamp:.1f}°")
        return

    print("=== 中位与基本姿态 ===")
    show(0, 0, 52.5, "全 90 的正解（抬到最高）")
    show(30, 0, 20, "正前方，中高")
    show(35, 0, 10, "正前方，偏低")

    print("\n=== 正前方（y=0）不同高度 ===")
    for z in (5, 10, 15, 20, 25, 30):
        show(25, 0, z, f"z={z}")

    print("\n=== 同一高度不同距离 ===")
    for x in (15, 20, 25, 30, 35, 40):
        show(x, 0, 15, f"x={x}")

    print("\n=== 左右两侧 ===")
    for x, y in ((25, 10), (25, -10), (20, 15), (20, -15)):
        show(x, y, 15, "侧向")

    print("\n=== 应当失败的例子 ===")
    for x, y, z in ((45, 0, 5), (5, 0, 40), (0, 0, 10), (50, 0, 20), (20, 0, 0.5)):
        show(x, y, z, "禁区")


if __name__ == "__main__":
    main()