#!/usr/bin/env python3
"""Serial monitor for AIUI R818 mic array with proper protocol handling.

Implements the R818 serial protocol per the official documentation:
- Completes handshake (replies with ACK so R818 enters normal mode)
- Parses device messages (JSON payloads) for wake word events with angle/beam
- Can send host commands (manual wake, beam selection, etc.)

Protocol frame:
  [0] 0xA5       sync
  [1] 0x01       user ID
  [2] msg_type   0x01=handshake, 0x04=device, 0x05=host, 0xFF=ACK
  [3:5] length   little-endian, payload length
  [5:7] msg_id   little-endian
  [7:7+len] payload  (JSON for device/host messages)
  [last] checksum    ~sum(all other bytes) + 1, truncated to uint8
"""

import sys
import time
import json
import signal
import struct
import serial

PORT = "/dev/ttyUSB1"
BAUD = 115200

SYNC = 0xA5
MSG_HANDSHAKE = 0x01
MSG_DEVICE = 0x04
MSG_HOST = 0x05
MSG_ACK = 0xFF

HEADER_SIZE = 7  # sync(1) + uid(1) + type(1) + len(2) + msgid(2)


def calc_checksum(data: bytes) -> int:
    """Calculate checksum: ~sum(all bytes) + 1, as uint8."""
    return (~sum(data) + 1) & 0xFF


def build_frame(msg_type: int, payload: bytes, msg_id: int = 0) -> bytes:
    """Build a complete R818 protocol frame."""
    length = len(payload)
    header = struct.pack("<BBBHH", SYNC, 0x01, msg_type, length, msg_id)
    frame_no_checksum = header + payload
    checksum = calc_checksum(frame_no_checksum)
    return frame_no_checksum + bytes([checksum])


def build_ack(msg_id: int) -> bytes:
    """Build ACK frame (same structure as handshake response)."""
    payload = bytes([0xA5, 0x00, 0x00, 0x00])
    return build_frame(MSG_ACK, payload, msg_id)


def build_host_command(cmd: dict, msg_id: int = 1) -> bytes:
    """Build a host command frame with JSON payload."""
    payload = json.dumps(cmd, ensure_ascii=False).encode("utf-8")
    return build_frame(MSG_HOST, payload, msg_id)


def parse_frame(buf: bytes):
    """Try to parse one frame from buffer.
    Returns (frame_dict, consumed_bytes) or (None, skip_bytes).
    """
    if len(buf) < HEADER_SIZE + 1:  # need at least header + checksum
        return None, 0

    if buf[0] != SYNC:
        # Find next sync byte
        idx = buf.find(bytes([SYNC]), 1)
        return None, idx if idx > 0 else len(buf)

    sync, uid, msg_type, length, msg_id = struct.unpack_from("<BBBHH", buf, 0)
    total_len = HEADER_SIZE + length + 1  # +1 for checksum

    if len(buf) < total_len:
        return None, 0  # need more data

    frame_data = buf[:total_len]
    payload = frame_data[HEADER_SIZE:HEADER_SIZE + length]
    checksum = frame_data[-1]
    expected = calc_checksum(frame_data[:-1])

    result = {
        "msg_type": msg_type,
        "msg_id": msg_id,
        "length": length,
        "payload": payload,
        "checksum_ok": checksum == expected,
    }

    return result, total_len


def handle_device_message(payload: bytes, msg_id: int, ser: serial.Serial):
    """Parse and display a device message (JSON from R818)."""
    try:
        text = payload.decode("utf-8")
        data = json.loads(text)
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        print(f"  [WARN] Cannot parse device msg: {e}")
        print(f"  Raw: {payload.hex()}")
        return

    ts = time.strftime("%H:%M:%S")
    msg_type = data.get("type", "unknown")

    if msg_type == "aiui_event":
        content = data.get("content", {})
        event_type = content.get("eventType")
        beam = content.get("arg1")
        info = content.get("info", {})

        if event_type == 4:
            # Wake word detected!
            keyword = info.get("keyword", "?")
            angle = info.get("angle", "?")
            score = info.get("score", "?")
            print(f"\033[1;32m[{ts}] >>> WAKE WORD DETECTED <<<\033[0m")
            print(f"\033[1;32m  Keyword: {keyword}\033[0m")
            print(f"\033[1;32m  Angle:   {angle}°\033[0m")
            print(f"\033[1;32m  Beam:    {beam}\033[0m")
            print(f"\033[1;32m  Score:   {score}\033[0m")
            print(f"\033[1;32m  Full info: {json.dumps(info, ensure_ascii=False)}\033[0m")
        else:
            print(f"[{ts}] AIUI Event type={event_type} beam={beam} info={json.dumps(info, ensure_ascii=False)}")
    else:
        print(f"[{ts}] Device msg: {json.dumps(data, ensure_ascii=False, indent=2)}")

    # Send ACK for device message
    ack = build_ack(msg_id)
    ser.write(ack)


def main():
    print(f"[R818 Monitor] Connecting to {PORT} @ {BAUD}...")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.1)
    except serial.SerialException as e:
        print(f"[ERROR] Cannot open {PORT}: {e}")
        sys.exit(1)

    def cleanup(sig, frame):
        print("\n[Monitor] Shutting down...")
        ser.close()
        sys.exit(0)

    signal.signal(signal.SIGINT, cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    print("[Monitor] Connected. Waiting for R818 handshake...\n")

    buf = b""
    handshake_done = False
    handshake_count = 0
    host_msg_id = 100  # counter for our outgoing messages

    while True:
        chunk = ser.read(512)
        if chunk:
            buf += chunk

        # Process frames
        while True:
            frame, consumed = parse_frame(buf)
            if consumed == 0 and frame is None:
                break
            if frame is None:
                buf = buf[consumed:]
                continue

            buf = buf[consumed:]
            ts = time.strftime("%H:%M:%S")

            if frame["msg_type"] == MSG_HANDSHAKE:
                handshake_count += 1
                if not handshake_done:
                    # Reply with ACK to complete handshake
                    ack = build_ack(frame["msg_id"])
                    ser.write(ack)
                    handshake_done = True
                    print(f"[{ts}] Handshake #{handshake_count} received — ACK sent!")
                    print(f"[{ts}] R818 should now enter normal mode.")
                    print(f"[{ts}] Listening for wake word events...\n")
                else:
                    # R818 keeps sending handshakes — keep replying
                    ack = build_ack(frame["msg_id"])
                    ser.write(ack)
                    if handshake_count % 20 == 0:
                        print(f"  [{ts}] (handshake #{handshake_count}, still replying...)")

            elif frame["msg_type"] == MSG_DEVICE:
                handle_device_message(frame["payload"], frame["msg_id"], ser)

            elif frame["msg_type"] == MSG_ACK:
                print(f"[{ts}] ACK received for msg_id={frame['msg_id']}")

            else:
                print(f"[{ts}] Unknown msg type=0x{frame['msg_type']:02x} "
                      f"id={frame['msg_id']} len={frame['length']} "
                      f"payload={frame['payload'].hex()}")


if __name__ == "__main__":
    main()
