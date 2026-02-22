#!/usr/bin/env python3
"""Reboot the R818 mic array by power-cycling its USB port.

Uses uhubctl to toggle power on all USB ports (10s off), then waits
for the R818 XFM-DP device to re-enumerate and serial handshakes to resume.

Usage:
    python3 r818_reboot.py          # reboot and wait for ready
    python3 r818_reboot.py --quick  # reboot, don't wait for handshake
"""

import subprocess
import sys
import time
import glob


def run(cmd):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True)


def usb_has_device(name="XFM-DP"):
    r = run("lsusb")
    return name in r.stdout


def serial_port():
    ports = sorted(glob.glob("/dev/ttyUSB*"))
    return ports[0] if ports else None


def reboot_r818(off_seconds=10):
    print(f"[R818 Reboot] Powering off all USB ports for {off_seconds}s...")
    run("sudo uhubctl -l 1 -a off")
    run("sudo uhubctl -l 3 -a off")
    time.sleep(off_seconds)

    print("[R818 Reboot] Powering on...")
    run("sudo uhubctl -l 1 -a on")
    run("sudo uhubctl -l 3 -a on")

    print("[R818 Reboot] Waiting for R818 to enumerate...")
    deadline = time.time() + 20
    while time.time() < deadline:
        if usb_has_device("XFM-DP"):
            print("[R818 Reboot] XFM-DP USB audio device found!")
            return True
        time.sleep(1)

    print("[R818 Reboot] WARNING: XFM-DP not found after 20s")
    return False


def wait_for_handshake(timeout=15):
    port = serial_port()
    if not port:
        print("[R818 Reboot] No serial port found")
        return False

    import serial
    import struct

    print(f"[R818 Reboot] Waiting for handshake on {port}...")
    ser = serial.Serial(port, 115200, timeout=0.5)
    ser.reset_input_buffer()

    SYNC = 0xA5
    deadline = time.time() + timeout
    buf = b""

    while time.time() < deadline:
        chunk = ser.read(256)
        if not chunk:
            continue
        buf += chunk

        # Look for handshake frame: A5 01 01 04 00 ...
        while len(buf) >= 12:
            idx = buf.find(bytes([SYNC]))
            if idx < 0:
                buf = b""
                break
            if idx > 0:
                buf = buf[idx:]
            if len(buf) < 8:
                break

            if buf[1] == 0x01 and buf[2] == 0x01:  # handshake
                # Send ACK
                msg_id = struct.unpack_from("<H", buf, 5)[0]
                payload = bytes([0xA5, 0x00, 0x00, 0x00])
                header = struct.pack("<BBBHH", 0xA5, 0x01, 0xFF, 4, msg_id)
                frame = header + payload
                checksum = (~sum(frame) + 1) & 0xFF
                ser.write(frame + bytes([checksum]))
                ser.close()
                print("[R818 Reboot] Handshake complete — R818 ready!")
                return True

            length = struct.unpack_from("<H", buf, 3)[0]
            total = 7 + length + 1
            if len(buf) < total:
                break
            buf = buf[total:]

    ser.close()
    print("[R818 Reboot] No handshake received within timeout")
    return False


def is_r818_alive():
    """Check if R818 USB audio and serial are both responsive."""
    if not usb_has_device("XFM-DP"):
        return False
    port = serial_port()
    if not port:
        return False
    try:
        import serial
        ser = serial.Serial(port, 115200, timeout=1)
        data = ser.read(256)
        ser.close()
        return len(data) > 0
    except:
        return False


def ensure_ready(force=False):
    """Ensure R818 is ready. Only reboots if necessary (or force=True)."""
    if not force and is_r818_alive():
        print("[R818] Already alive, skipping reboot.")
        port = serial_port()
        # Still do handshake ACK in case it's waiting
        if port:
            wait_for_handshake(timeout=3)
        return True

    ok = reboot_r818()
    if not ok:
        return False
    time.sleep(2)
    return wait_for_handshake()


def main():
    quick = "--quick" in sys.argv
    force = "--force" in sys.argv

    if force or not is_r818_alive():
        ok = reboot_r818()
        if not ok:
            sys.exit(1)
        if quick:
            print("[R818 Reboot] Done (quick mode, no handshake)")
            sys.exit(0)
        time.sleep(2)
        if wait_for_handshake():
            print("[R818 Reboot] R818 fully operational.")
        else:
            print("[R818 Reboot] R818 USB is up but handshake failed.")
            sys.exit(1)
    else:
        print("[R818] Already alive, no reboot needed.")
        print("[R818] Use --force to reboot anyway.")


if __name__ == "__main__":
    main()
