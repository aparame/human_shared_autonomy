#!/usr/bin/env python3
"""Robotiq 2F grasp test over RS-485, without the arm.

Opens the gripper, waits for you to put a block between the fingers, closes
it (to position 255, the end of travel, or --pos), and prints the status
every 50 ms while it moves: gOBJ (0 moving, 2 stopped on an object while
closing, 3 reached the requested position), position and motor current.

  python3 tools/gripper_test.py            # open, Enter, close to 255, report
  python3 tools/gripper_test.py --status   # just print the status (no motion)

Don't run it while pick_place / jog / calibrate_workspace use the gripper.
"""
import argparse
import time

import serial

PORT = "/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAWYT952-if00-port0"
OBJ = {0: "moving", 1: "stopped on contact (opening)", 2: "STOPPED ON OBJECT (closing)", 3: "reached requested position"}


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def frame(b):
    c = crc16(b)
    return bytes(b) + bytes([c & 0xFF, c >> 8])


class Gripper:
    def __init__(self, port, slave):
        self.s = serial.Serial(port, 115200, timeout=0.2)
        self.slave = slave

    def status(self):
        self.s.reset_input_buffer()
        self.s.write(frame([self.slave, 4, 0x07, 0xD0, 0, 3]))
        r = self.s.read(11)
        if len(r) != 11:
            raise RuntimeError("no / short status reply: " + r.hex())
        b = r[3:9]
        return {"act": b[0] & 1, "sta": (b[0] >> 4) & 3, "obj": (b[0] >> 6) & 3, "fault": b[2] & 15,
                "req": b[3], "pos": b[4], "cur": b[5]}

    def command(self, pos, speed=128, force=100):
        regs = [0x0900, pos & 0xFF, (speed << 8) | force]
        body = [self.slave, 0x10, 0x03, 0xE8, 0, 3, 6]
        for v in regs:
            body += [v >> 8, v & 0xFF]
        self.s.reset_input_buffer()
        self.s.write(frame(body))
        self.s.read(8)

    def watch(self, target, timeout=3.0):
        t0 = time.time()
        moved = False
        while time.time() - t0 < timeout:
            st = self.status()
            moved |= st["obj"] == 0
            print(f"  t {time.time() - t0:4.2f} s  gOBJ {st['obj']} ({OBJ[st['obj']]:<28})  req {st['req']:3d}  "
                  f"pos {st['pos']:3d}  current {st['cur']:3d}  fault {st['fault']}")
            if moved and st["req"] == target and st["obj"] != 0:
                return st
            time.sleep(0.05)
        return self.status()


def show(st):
    mm = 86.36 * (1 - st["pos"] / 216)
    print(f"  -> gOBJ {st['obj']} = {OBJ[st['obj']]}, position {st['pos']} (~{mm:.1f} mm with pick_place's mapping), "
          f"current {st['cur']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--slave", type=int, default=9)
    ap.add_argument("--pos", type=int, default=255, help="close to this position count (default 255 = end of travel)")
    ap.add_argument("--open", type=int, default=80, help="open to this count (default 80 = 54 mm)")
    ap.add_argument("--status", action="store_true", help="only print the status")
    a = ap.parse_args()
    g = Gripper(a.port, a.slave)
    if a.status:
        show(g.status())
        return
    print("Opening...")
    g.command(a.open)
    show(g.watch(a.open))
    input("\nPut a block between the fingers (where pick_place would grasp it), then press Enter to close... ")
    print("Closing...")
    g.command(a.pos)
    show(g.watch(a.pos))
    input("\nPress Enter to open again and finish... ")
    g.command(a.open)
    g.watch(a.open)


if __name__ == "__main__":
    main()
