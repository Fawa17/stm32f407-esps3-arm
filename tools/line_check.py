"""直线插补校验：把 S3 固件 line_task 的做法在电脑上重放一遍，
量一量"每 50ms 解一次 IK"到底有多直（末端轨迹与理想直线的最大偏差）。

用法：python line_check.py [x0 y0 z0 x1 y1 z1]
默认跑一条从 (30,0,20) 到 (35,10,25) 的斜线。
"""

import math
import sys

import ik_points as ik

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

STEP_MS = 50


def round_angles(servo):
    out = []
    for v in servo[:4]:
        s = int(v + 0.5)
        out.append(0 if s < 0 else (180 if s > 180 else s))
    return out


def run_line(p0, p1, ms=800):
    steps = max(1, ms // STEP_MS)
    pts = []
    fails = 0
    for k in range(1, steps + 1):
        t = k / steps
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        z = p0[2] + (p1[2] - p0[2]) * t

        ok, t_servo, err, clamp = ik.solve(x, y, z, 0.0, False)
        if not ok:
            fails += 1
            continue

        a = round_angles(t_servo)
        fx, fy, fz = ik.fk(a[0], a[1], a[2], a[3])
        pts.append((t, (x, y, z), (fx, fy, fz)))

    return steps, fails, pts


def max_dev(pts, p0, p1):
    """每个实际末端点，到理想直线的垂直距离（cm）。"""
    vx, vy, vz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    L2 = vx * vx + vy * vy + vz * vz
    worst = 0.0
    for _t, _ideal, (fx, fy, fz) in pts:
        wx, wy, wz = fx - p0[0], fy - p0[1], fz - p0[2]
        s = 0.0 if L2 == 0 else (wx * vx + wy * vy + wz * vz) / L2
        s = min(1.0, max(0.0, s))
        dx, dy, dz = fx - (p0[0] + vx * s), fy - (p0[1] + vy * s), fz - (p0[2] + vz * s)
        worst = max(worst, math.sqrt(dx * dx + dy * dy + dz * dz))
    return worst


CASES = [
    ((30, 0, 20), (35, 10, 25)),
    ((30, 0, 20), (30, 10, 20)),
    ((30, 0, 20), (30, 0, 30)),
    ((25, 0, 25), (35, 0, 25)),
    ((35, 0, 15), (28, 8, 22)),
]

if len(sys.argv) >= 7:
    p0 = tuple(float(v) for v in sys.argv[1:4])
    p1 = tuple(float(v) for v in sys.argv[4:7])
    CASES = [(p0, p1)]

def joint_space_dev(p0, p1, ms=800):
    """对照组：不做笛卡尔插补，直接把两端关节角线性插值（固件原来的做法）。"""
    steps = max(1, ms // STEP_MS)
    ok0, s0, _, _ = ik.solve(*p0, 0.0, False)
    ok1, s1, _, _ = ik.solve(*p1, 0.0, False)
    if not (ok0 and ok1):
        return float("nan")
    pts = []
    for k in range(1, steps + 1):
        t = k / steps
        a = [int(s0[i] + (s1[i] - s0[i]) * t + 0.5) for i in range(4)]
        fx, fy, fz = ik.fk(*a)
        pts.append((t, (0, 0, 0), (fx, fy, fz)))
    return max_dev(pts, p0, p1)


print(f"每段 {STEP_MS}ms；角度按固件一样四舍五入到 1°\n")
print(f"{'直线':<32}{'段数':>5}{'无解':>5}{'直线插补偏差':>13}{'关节空间偏差':>14}")
print("-" * 70)

for p0, p1 in CASES:
    steps, fails, pts = run_line(p0, p1)
    dev = max_dev(pts, p0, p1) if pts else float("nan")
    base = joint_space_dev(p0, p1)
    name = f"({p0[0]:g},{p0[1]:g},{p0[2]:g})→({p1[0]:g},{p1[1]:g},{p1[2]:g})"
    print(f"{name:<32}{steps:>5}{fails:>5}{dev:>11.3f} cm{base:>11.3f} cm")

print("-" * 70)
print("偏差 = 实际末端轨迹到理想直线的最大垂直距离（越小越直）。")