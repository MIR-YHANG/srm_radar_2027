#!/usr/bin/env python3
"""模拟 RM2027 裁判系统常规链路串口，用于本地虚拟串口联调。"""

import os
import signal
import struct
import subprocess
import time
import tty

RADAR_PORT = "/tmp/vserial_radar"
REF_PORT = "/tmp/vserial_referee"
NAMES = ["1号", "2号(保留)", "3号", "4号", "5号(保留)", "7号哨兵"]


def calc_crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8C) if (crc & 1) else (crc >> 1)
    return crc


def calc_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8408) if (crc & 1) else (crc >> 1)
    return crc


def build_frame(cmd: int, body: bytes, seq: int) -> bytes:
    head4 = struct.pack("<BHB", 0xA5, len(body), seq & 0xFF)
    packet = head4 + bytes([calc_crc8(head4)]) + struct.pack("<H", cmd) + body
    return packet + struct.pack("<H", calc_crc16(packet))


def parse_rx(buf: bytearray) -> None:
    while len(buf) >= 9:
        idx = buf.find(b"\xA5")
        if idx < 0:
            buf.clear()
            return
        if idx > 0:
            del buf[:idx]
        if len(buf) < 5:
            return
        if calc_crc8(bytes(buf[:4])) != buf[4]:
            del buf[0]
            continue
        length, seq = struct.unpack("<HB", bytes(buf[1:4]))
        total = length + 9
        if total > 256:
            del buf[0]
            continue
        if len(buf) < total:
            return
        cmd = struct.unpack("<H", bytes(buf[5:7]))[0]
        got_crc16 = struct.unpack("<H", bytes(buf[total - 2 : total]))[0]
        if calc_crc16(bytes(buf[: total - 2])) != got_crc16:
            del buf[0]
            continue

        if cmd == 0x0305 and length == 48:
            coords = struct.unpack("<24H", bytes(buf[7:55]))
            parts = []
            for i in range(6):
                ex, ey = coords[i * 2], coords[i * 2 + 1]
                if ex or ey:
                    parts.append(f"敌{NAMES[i]}=({ex}cm,{ey}cm)")
            for i in range(6):
                ax, ay = coords[12 + i * 2], coords[12 + i * 2 + 1]
                if ax or ay:
                    parts.append(f"己{NAMES[i]}=({ax}cm,{ay}cm)")
            coord_str = " ".join(parts) if parts else "全0(未识别)"
            print(f"[雷达 -> 假裁判] 收到 0x0305 (57字节, seq={seq}): {coord_str}", flush=True)
        elif cmd == 0x0301 and length == 19:
            sub_cmd, sender_id, receiver_id, vuln_cmd, pwd_cmd = struct.unpack("<HHHBB", bytes(buf[7:15]))
            pwd_bytes = bytes(buf[15:21])
            armor_cmd, cx, cy = struct.unpack("<BHH", bytes(buf[21:26]))
            if sub_cmd == 0x0121:
                pwd_str = pwd_bytes.decode("ascii", errors="replace") if any(pwd_bytes) else "(空)"
                print(
                    f"[雷达 -> 假裁判] 收到 0x0301/0x0121 (28字节, seq={seq}): "
                    f"发送者={sender_id} 接收者=0x{receiver_id:04X} | 易伤计数={vuln_cmd} | "
                    f"密钥指令={pwd_cmd} 密钥={pwd_str} | 加固计数={armor_cmd} 圆心=({cx}mm,{cy}mm)",
                    flush=True,
                )

        del buf[:total]


def main() -> None:
    for p in (RADAR_PORT, REF_PORT):
        if os.path.exists(p):
            os.unlink(p)

    socat = subprocess.Popen(
        ["socat", f"pty,raw,echo=0,link={RADAR_PORT}", f"pty,raw,echo=0,link={REF_PORT}"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    running = True

    def stop_handler(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    fd = -1
    try:
        for _ in range(40):
            if os.path.exists(RADAR_PORT) and os.path.exists(REF_PORT):
                break
            time.sleep(0.05)

        fd = os.open(REF_PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(fd)
        print(f"虚拟串口已就绪: 雷达节点请连 {RADAR_PORT}（按 Ctrl+C 退出）", flush=True)

        remain = 420
        seq = 0
        last_tx = 0.0
        rx_buf = bytearray()

        while running:
            now = time.time()
            if now - last_tx >= 1.0:
                last_tx = now
                f_robot = build_frame(0x0201, struct.pack("<BBHHHHHfB", 9, 1, 500, 500, 0, 0, 0, 0.0, 0), seq)
                f_game = build_frame(0x0001, struct.pack("<BHQ", 0x41, remain, int(now)), seq + 1)
                f_mark = build_frame(0x020C, struct.pack("<H", 0x0005), seq + 2)
                f_info = build_frame(0x020E, struct.pack("<BBHHH", 2, 0, 0, 0, 0), seq + 3)
                os.write(fd, f_robot + f_game + f_mark + f_info)
                print(
                    f"[假裁判 -> 雷达] 已发送: 红方ID=9, 剩余时间={remain}s, 易伤位=0x0005, 双倍易伤机会=2",
                    flush=True,
                )
                seq = (seq + 4) & 0xFF
                remain = remain - 1 if remain > 0 else 420

            try:
                chunk = os.read(fd, 256)
                if chunk:
                    rx_buf.extend(chunk)
                    parse_rx(rx_buf)
            except BlockingIOError:
                pass

            time.sleep(0.02)
    finally:
        if fd >= 0:
            os.close(fd)
        socat.terminate()
        socat.wait()
        for p in (RADAR_PORT, REF_PORT):
            if os.path.exists(p):
                os.unlink(p)
        print("\n虚拟串口已关闭并清理。", flush=True)


if __name__ == "__main__":
    main()
