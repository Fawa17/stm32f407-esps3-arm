"""扫描当前几何下的可达边界：每个高度 z 的最远/最近水平半径。

直接复用 tools/ik_points.py 里的 solve()（与固件 arm_ik.h 同一套 web5 算法），
所以这份表就是"固件认为能到 / 不能到"的边界，而不是纸上几何。
"""
import sys
import io

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")

import ik_points as ik

RMAX = 60.0      # 扫到 60cm 足够覆盖
STEP = 0.5       # 半径步长 0.5cm


def scan_height(z, auto):
    """返回 (rho_min, rho_max)；不可达返回 (None, None)。"""
    lo = hi = None
    r = 0.5
    while r <= RMAX:
        ok, _servo, _err, _clamp = ik.solve(r, 0.0, z, 0.0, auto)
        if ok:
            if lo is None:
                lo = r
            hi = r
        r += STEP
    return lo, hi


def main():
    print("几何: D1=%.3f A1=%.3f A2=%.3f A3=%.3f cm" % (ik.D1, ik.A1, ik.A2, ik.A3))
    print("")
    print(" 高度z |  最近半径  最远半径  (工具水平) |  最近半径  最远半径  (随臂)")
    print("-------+--------------------------------+------------------------------")
    z = 0.0
    while z <= 55.0 + 1e-9:
        a_lo, a_hi = scan_height(z, False)
        b_lo, b_hi = scan_height(z, True)
        fa = ("%8.1f  %8.1f" % (a_lo, a_hi)) if a_lo is not None else "       -         -"
        fb = ("%8.1f  %8.1f" % (b_lo, b_hi)) if b_lo is not None else "       -         -"
        print("%6.1f | %s | %s" % (z, fa, fb))
        z += 5.0


if __name__ == "__main__":
    main()