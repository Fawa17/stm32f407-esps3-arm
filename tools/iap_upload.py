# -*- coding: utf-8 -*-
"""给 STM32（F407）刷应用固件 —— 走 ESP32-S3 的 HTTP 接口，或者直接串口。

两种用法：

  1) 通过 ESP32-S3（推荐，手机/电脑都能用）
         python tools\\iap_upload.py hand_app.bin --http http://10.55.213.198/

  2) 用 USB-TTL 直连 STM32 的 USART1（PA9/PA10，115200）
         python tools\\iap_upload.py hand_app.bin --serial COM8

  3) 只看看能不能通，不真发
         python tools\\iap_upload.py hand_app.bin --dry-run

固件从哪来：Keil 编译应用工程后自动生成 MDK-ARM\\hand_app.bin
（工程里 After-Build 调了 fromelf）。

注意：第一次务必先用 ST-Link 烧一次引导程序 bootloader.hex（0x08000000），
      否则应用区没有东西可跳，板子会停在引导里等着 SWD。
"""

import argparse
import os
import sys
import time
import zlib

CHUNK = 40                 # 每帧 40 字节（hex 80 字符，STM32 行缓冲 96）
DEFAULT_BIN = r"C:\STM32\smart hand\MDK-ARM\hand_app.bin"


def human(n):
    return "%.1f KB" % (n / 1024.0)


# --------------------------------------------------------------------------- #
# HTTP 模式：整个 bin 作为 body POST 给 ESP32-S3，由它拆帧转串口
# --------------------------------------------------------------------------- #
def upload_http(path, base, timeout):
    import urllib.request

    data = open(path, "rb").read()
    url = base.rstrip("/") + "/update_stm32"

    print("[i] 目标 : %s" % url)
    print("[i] 固件 : %s (%d 字节, CRC32=0x%08X)" % (path, len(data), zlib.crc32(data) & 0xFFFFFFFF))

    req = urllib.request.Request(
        url, data=data,
        headers={"Content-Type": "application/octet-stream"},
        method="POST",
    )

    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            body = r.read().decode("utf-8", "replace")
            code = r.status
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", "replace")
        code = e.code
    except Exception as e:                                    # noqa: BLE001
        print("[x] 连不上 ESP32-S3：%s" % e)
        print("    1) 确认手机/电脑连的是同一个热点")
        print("    2) 先浏览器打开 %s/ 看得到控制台" % base)
        return 1

    dt = time.time() - t0
    print("[%s] HTTP %d  用时 %.1fs" % ("OK" if code == 200 else "FAIL", code, dt))
    print("     %s" % body)
    if code != 200:
        return 1

    print("[i] STM32 正在重启并安装固件（约 3 秒），之后会自动跳到新程序")
    return 0


# --------------------------------------------------------------------------- #
# 串口模式：自己发 U / W / E 三条命令
# --------------------------------------------------------------------------- #
class SerialLink(object):
    def __init__(self, port, baud):
        import serial
        self.sp = serial.Serial(port, baud, timeout=0.1)

    def send(self, line):
        self.sp.write((line + "\n").encode("ascii"))
        self.sp.flush()

    def wait_ack(self, timeout=3.0):
        """读一行，返回 b'OK' / b'ERR' / None。"""
        deadline = time.time() + timeout
        buf = b""
        while time.time() < deadline:
            chunk = self.sp.read(1)
            if not chunk:
                continue
            if chunk == b"\n":
                line = buf.strip()
                buf = b""
                if line.startswith(b"OK"):
                    return b"OK"
                if line.startswith(b"ERR"):
                    return b"ERR"
                # 其他状态帧（ST, HB, VR）忽略
            elif chunk != b"\r":
                buf += chunk
        return None

    def close(self):
        self.sp.close()


def upload_serial(path, port, baud):
    data = open(path, "rb").read()
    crc = zlib.crc32(data) & 0xFFFFFFFF

    print("[i] 端口 : %s @ %d" % (port, baud))
    print("[i] 固件 : %s (%d 字节, CRC32=0x%08X)" % (path, len(data), crc))

    try:
        link = SerialLink(port, baud)
    except Exception as e:                                    # noqa: BLE001
        print("[x] 打不开串口：%s" % e)
        print("    确认没有别的软件占着它（Keil/串口助手/ESP-IDF monitor）")
        return 1

    try:
        print("[1/3] 擦除暂存区（1~2 秒）…")
        link.send("U,%d,0" % len(data))
        if link.wait_ack(8.0) != b"OK":
            print("[x] U 命令没有 OK：STM32 没进 IAP 或固件太旧")
            return 1

        print("[2/3] 传输数据 …")
        done = 0
        t0 = time.time()
        while done < len(data):
            block = data[done:done + CHUNK]
            link.send("W,%d,%s" % (done, block.hex().upper()))
            if link.wait_ack(1.5) != b"OK":
                print("[x] 第 %d 字节处失败" % done)
                return 1
            done += len(block)
            if done % 4000 < len(block):
                pct = done * 100.0 / len(data)
                print("      %6d / %d  (%.0f%%)  %.1f KB/s"
                      % (done, len(data), pct, done / 1024.0 / max(time.time() - t0, 0.001)))

        print("[3/3] 校验并重启 …")
        link.send("E,%d" % crc)
        if link.wait_ack(5.0) != b"OK":
            print("[x] 校验失败（crc 0x%08X）—— 数据在传输中出错，重来一次" % crc)
            return 1

        print("[OK] 升级完成，STM32 正在重启")
        return 0
    finally:
        link.close()


def main():
    p = argparse.ArgumentParser(description="给 STM32 刷应用固件（串口 IAP）")
    p.add_argument("bin", nargs="?", default=DEFAULT_BIN, help="hand_app.bin 路径")
    p.add_argument("--http", help="ESP32-S3 地址，例如 http://10.55.213.198/")
    p.add_argument("--serial", help="直连串口，例如 COM8")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--timeout", type=float, default=180.0, help="HTTP 总超时（秒）")
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args()

    if not os.path.isfile(args.bin):
        print("[x] 找不到固件：%s" % args.bin)
        print("    先在 Keil 里编译应用工程（会在 MDK-ARM\\ 下生成 hand_app.bin）")
        return 2

    data = open(args.bin, "rb").read()
    print("[i] %s  %s  CRC32=0x%08X" % (args.bin, human(len(data)), zlib.crc32(data) & 0xFFFFFFFF))

    if args.dry_run:
        print("[i] dry-run：只检查文件与 CRC，不发送")
        print("    帧数 = %d（每帧 %d 字节）" % ((len(data) + CHUNK - 1) // CHUNK, CHUNK))
        return 0

    if args.serial:
        return upload_serial(args.bin, args.serial, args.baud)
    if args.http:
        return upload_http(args.bin, args.http, args.timeout)

    print("[x] 要指定 --http <ESP地址> 或 --serial <COM口>")
    return 2


if __name__ == "__main__":
    sys.exit(main())