#!/usr/bin/env python3
"""R818 Real-Time DOA (Direction of Arrival) — Hardware Mode.

Uses r818_doa_hw running on the R818 SoC for true multi-channel DOA estimation.
All 6 microphones are captured simultaneously on the R818 (no sequential beam
scanning), and DOA results are streamed to the Pi over UART at 30Hz.

This script manages the R818 process lifecycle, reads DOA events from serial,
and displays a PID-smoothed animated polar plot in the terminal.

Requirements: pyserial
Hardware: R818 6-mic circular array via USB serial + ADB
"""

import argparse
import glob
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import sys
import threading
import time


# ─── R818 Serial Protocol Constants ─────────────────────────────────────────

SYNC = 0xA5
MSG_HANDSHAKE = 0x01
MSG_DEVICE = 0x04
MSG_HOST = 0x05
MSG_ACK = 0xFF
HEADER_SIZE = 7  # sync(1) + uid(1) + type(1) + len(2) + msgid(2)

# ─── Protocol helpers ────────────────────────────────────────────────────────

def calc_checksum(data: bytes) -> int:
    return (~sum(data) + 1) & 0xFF

def build_frame(msg_type: int, payload: bytes, msg_id: int = 0) -> bytes:
    header = struct.pack("<BBBHH", SYNC, 0x01, msg_type, len(payload), msg_id)
    frame = header + payload
    return frame + bytes([calc_checksum(frame)])

def build_ack(msg_id: int) -> bytes:
    return build_frame(MSG_ACK, bytes([0xA5, 0x00, 0x00, 0x00]), msg_id)

def parse_frame(buf: bytes):
    if len(buf) < HEADER_SIZE + 1:
        return None, 0
    if buf[0] != SYNC:
        idx = buf.find(bytes([SYNC]), 1)
        return None, idx if idx > 0 else len(buf)
    sync, uid, msg_type, length, msg_id = struct.unpack_from("<BBBHH", buf, 0)
    total_len = HEADER_SIZE + length + 1
    if len(buf) < total_len:
        return None, 0
    frame_data = buf[:total_len]
    payload = frame_data[HEADER_SIZE:HEADER_SIZE + length]
    checksum = frame_data[-1]
    expected = calc_checksum(frame_data[:-1])
    return {
        "msg_type": msg_type,
        "msg_id": msg_id,
        "length": length,
        "payload": payload,
        "checksum_ok": checksum == expected,
    }, total_len


# ─── SerialHandler ───────────────────────────────────────────────────────────

class SerialHandler:
    """Threaded serial reader for R818 protocol. Captures DOA events from
    the hardware DOA estimator running on the R818."""

    LOG_PATH = "/home/shirox/workspace/logs/r818_events.jsonl"

    def __init__(self, print_live=False):
        import serial as pyserial
        self._serial_mod = pyserial
        self._print_live = print_live

        self.port_path = self._detect_port()
        self.ser = pyserial.Serial(self.port_path, 115200, timeout=0.1)
        self.ser.reset_input_buffer()

        self._buf = b""
        self._lock = threading.Lock()
        self._running = True

        # Hardware DOA state
        self._hw_doa = None       # dict: {"angle", "beam", "power", "ts"}
        self._hw_doa_count = 0    # total hardware DOA events received

        # Open event log
        os.makedirs(os.path.dirname(self.LOG_PATH), exist_ok=True)
        self._log = open(self.LOG_PATH, "a")

        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _detect_port(self):
        ports = sorted(glob.glob("/dev/ttyUSB*"))
        if not ports:
            raise RuntimeError("No /dev/ttyUSB* found — is R818 connected?")
        return ports[0]

    def _log_event(self, entry: dict):
        entry["ts"] = time.time()
        entry["iso"] = time.strftime("%H:%M:%S")
        line = json.dumps(entry, ensure_ascii=False)
        self._log.write(line + "\n")
        self._log.flush()
        if self._print_live:
            print(line, flush=True)

    def _handle_device_msg(self, payload: bytes, msg_id: int):
        """Parse device message, extract angle/beam/power."""
        try:
            data = json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._log_event({"type": "parse_error", "raw": payload.hex()})
            return

        self._log_event({"type": "device_msg", "msg_id": msg_id, "data": data})

        # ACK the device message
        ack = build_ack(msg_id)
        self.ser.write(ack)

        # Extract angle/beam/power from AIUI event
        if data.get("type") == "aiui_event":
            content = data.get("content", {})
            info = content.get("info", {})

            # Hardware DOA sends info.ivw.{angle, power, beam}
            ivw = info.get("ivw", info)
            angle = ivw.get("angle")
            beam = ivw.get("beam", content.get("arg1"))
            power = ivw.get("power", 0)

            if angle is not None:
                self._hw_doa = {
                    "angle": angle,
                    "beam": beam,
                    "power": power,
                    "ts": time.time(),
                }
                self._hw_doa_count += 1

    def _reader_loop(self):
        while self._running:
            try:
                chunk = self.ser.read(512)
            except Exception:
                if self._running:
                    time.sleep(0.1)
                continue

            if not chunk:
                continue

            with self._lock:
                self._buf += chunk

                while True:
                    frame, consumed = parse_frame(self._buf)
                    if consumed == 0 and frame is None:
                        break
                    if frame is None:
                        self._buf = self._buf[consumed:]
                        continue
                    self._buf = self._buf[consumed:]

                    if frame["msg_type"] == MSG_HANDSHAKE:
                        ack = build_ack(frame["msg_id"])
                        self.ser.write(ack)
                    elif frame["msg_type"] == MSG_DEVICE:
                        self._handle_device_msg(
                            frame["payload"], frame["msg_id"])
                    elif frame["msg_type"] == MSG_ACK:
                        pass  # expected

    def get_hw_doa(self):
        """Return latest hardware DOA event, or None."""
        with self._lock:
            return self._hw_doa.copy() if self._hw_doa else None

    @property
    def hw_doa_count(self):
        with self._lock:
            return self._hw_doa_count

    def close(self):
        self._running = False
        self._thread.join(timeout=2)
        self.ser.close()
        self._log.close()


# ─── TerminalUI ──────────────────────────────────────────────────────────────

class TerminalUI:
    """Full-screen ANSI terminal display with polar plot."""

    R = "\033[0m"    # reset
    B = "\033[1m"    # bold
    D = "\033[2m"    # dim
    GR = "\033[32m"  # green
    YL = "\033[33m"  # yellow
    RD = "\033[31m"  # red
    CY = "\033[36m"  # cyan
    WH = "\033[37m"  # white

    # Waveform intensity characters (low → high)
    WAVE_CHARS = " ·:░▒▓█"

    def __init__(self):
        self._n = 0
        self._t0 = time.time()
        # Ring buffer of raw DOA events for waveform display
        self._events = []  # list of (angle, power, timestamp)
        self._EVENT_MAX = 200
        self._EVENT_DECAY = 1.5  # seconds to fully decay
        sys.stdout.write("\033[?25l\033[2J")
        sys.stdout.flush()

    def _vislen(self, text: str) -> int:
        return len(re.sub(r"\033\[[0-9;?]*[a-zA-Z]", "", text))

    def _center(self, text: str, width: int) -> str:
        vis = self._vislen(text)
        pad = max(0, width - vis)
        left = pad // 2
        right = pad - left
        return " " * left + text + " " * right

    def _ljust(self, text: str, width: int) -> str:
        vis = self._vislen(text)
        return text + " " * max(0, width - vis)

    def push_event(self, angle: float, power: float):
        """Push a raw DOA event for waveform display (no PD filtering)."""
        now = time.time()
        self._events.append((angle, power, now))
        # Trim old events
        cutoff = now - self._EVENT_DECAY
        self._events = [(a, p, t) for a, p, t in self._events if t > cutoff]
        if len(self._events) > self._EVENT_MAX:
            self._events = self._events[-self._EVENT_MAX:]

    def _build_intensity(self):
        """Build 360-degree intensity profile from recent raw events."""
        intensity = [0.0] * 360
        now = time.time()
        for angle, power, ts in self._events:
            age = now - ts
            decay = max(0.0, 1.0 - age / self._EVENT_DECAY)
            if power <= 0:
                continue
            db = 10 * math.log10(power)
            strength = max(0.0, (db - 50) / 40.0) * decay
            # Spread across a ±15° lobe around the event angle
            for offset in range(-15, 16):
                idx = int(angle + offset) % 360
                # Gaussian-ish falloff
                w = math.exp(-0.5 * (offset / 6.0) ** 2)
                intensity[idx] = max(intensity[idx], strength * w)
        return intensity

    def draw(self, doa_deg: float, confidence: float, power: float,
             hw_rate: float, hw_count: int):
        self._n += 1

        try:
            term = shutil.get_terminal_size((80, 24))
            W, H = term.columns, term.lines
        except Exception:
            W, H = 80, 24

        if confidence > 0.7:
            cc, cl = self.GR, "HIGH"
        elif confidence > 0.4:
            cc, cl = self.YL, "MED"
        elif confidence > 0.2:
            cc, cl = self.RD, "LOW"
        else:
            cc, cl = self.D, "---"

        lines = []
        a = lines.append

        # ── Top border ──
        a(f"{self.B}{self.CY}{'━' * W}{self.R}")
        title = f"{self.B}{self.WH} R818 DOA — Hardware Mode {self.R}"
        a(self._center(title, W))
        a(f"{self.B}{self.CY}{'━' * W}{self.R}")

        # ── Big DOA display ──
        a("")
        doa_str = f"{doa_deg:5.1f}°"
        big_line = (f"  {self.B}{self.WH}DOA  {cc}{doa_str}{self.R}"
                    f"    {cc}{self.B}{cl}{self.R}"
                    f"  {self.D}confidence {confidence:.3f}{self.R}")
        a(self._ljust(big_line, W))

        # Stats line
        power_db = 10 * math.log10(power) if power > 0 else -96
        stats = (f"  {self.D}power: {power_db:.0f} dB"
                 f"    HW events: {hw_count}"
                 f"    rate: {hw_rate:.1f} Hz"
                 f"    frame #{self._n}{self.R}")
        a(self._ljust(stats, W))

        # ── Separator ──
        a(f"{self.CY}{'─' * W}{self.R}")

        # ── Polar plot fills remaining space ──
        OVERHEAD_ROWS = len(lines) + 3
        PH = max(7, H - OVERHEAD_ROWS)
        PW = max(15, W - 4)

        pcx, pcy = PW // 2, PH // 2
        rx = min(pcx - 2, int((pcy - 2) * 2.0))
        ry = min(pcy - 2, int(rx * 0.5))
        rx = max(4, rx)
        ry = max(3, ry)

        # Build raw intensity waveform (no PD filter)
        intensity = self._build_intensity()
        max_wave = 0.35  # max radius expansion ratio

        grid = [[" "] * PW for _ in range(PH)]

        # Waveform compass border — radius modulated by intensity
        for deg in range(0, 360, 1):
            plot_rad = math.radians(deg)
            # Map compass deg (0°=north, CW) to plot angle
            compass_deg = (90 - deg) % 360
            wave = intensity[compass_deg]
            wave_r = 1.0 + wave * max_wave

            gx = int(pcx + rx * wave_r * math.cos(plot_rad))
            gy = int(pcy - ry * wave_r * math.sin(plot_rad))
            if 0 <= gx < PW and 0 <= gy < PH:
                # Pick character based on intensity
                ci = min(len(self.WAVE_CHARS) - 1, int(wave * (len(self.WAVE_CHARS) - 1)))
                ch = self.WAVE_CHARS[max(1, ci)]  # at least '·'
                # Color: green=strong, yellow=med, dim=weak
                if wave > 0.6:
                    grid[gy][gx] = ch
                elif wave > 0.3:
                    grid[gy][gx] = ch
                else:
                    grid[gy][gx] = "·"

        # Degree tick marks at 0/90/180/270
        for tick_deg in [0, 90, 180, 270]:
            rad = math.radians(90 - tick_deg)
            lx = int(pcx + (rx + 4) * math.cos(rad))
            ly = int(pcy - (ry + 2) * math.sin(rad))
            label = f"{tick_deg}°"
            for i, ch in enumerate(label):
                xx = lx - len(label) // 2 + i
                if 0 <= xx < PW and 0 <= ly < PH:
                    grid[ly][xx] = ch

        # DOA arrow from center to edge
        doa_rad_plot = math.radians(90 - doa_deg)
        arrow_len = min(rx, ry * 2)
        for r in range(1, arrow_len + 1):
            t = r / arrow_len
            gx = int(pcx + t * rx * math.cos(doa_rad_plot))
            gy = int(pcy - t * ry * math.sin(doa_rad_plot))
            if 0 <= gx < PW and 0 <= gy < PH:
                grid[gy][gx] = "*" if r == arrow_len else "•"

        # Center
        grid[pcy][pcx] = "+"

        a(self._ljust(f"  {self.B}Polar Plot{self.R}", W))
        for row in grid:
            a("  " + "".join(row))

        # Footer
        a("")
        footer = f"  {self.D}•→* = DOA direction    Ctrl+C to exit{self.R}"
        a(self._ljust(footer, W))

        # ── Render ──
        buf = ["\033[H"]
        for line in lines:
            buf.append(self._ljust(line, W))
        remaining = H - len(lines)
        for _ in range(max(0, remaining)):
            buf.append(" " * W)
        sys.stdout.write("\n".join(buf))
        sys.stdout.flush()

    def cleanup(self):
        sys.stdout.write("\033[?25h\033[0m\033[2J\033[H")
        sys.stdout.flush()


# ─── PD Smooth Controllers ──────────────────────────────────────────────────

class SmoothPD:
    """Critically-damped PD controller for smooth animation of scalar values."""

    def __init__(self, kp=12.0, kd=None):
        self.kp = kp
        self.kd = kd if kd is not None else 2.0 * math.sqrt(kp)
        self.value = 0.0
        self.velocity = 0.0
        self._initialized = False

    def snap(self, target):
        self.value = target
        self.velocity = 0.0
        self._initialized = True

    def update(self, target, dt):
        if not self._initialized:
            self.snap(target)
            return self.value
        error = target - self.value
        accel = self.kp * error - self.kd * self.velocity
        self.velocity += accel * dt
        self.value += self.velocity * dt
        return self.value


class AngularPD(SmoothPD):
    """PD controller for angles (handles 0/360 wraparound)."""

    def update(self, target, dt):
        if not self._initialized:
            self.snap(target)
            return self.value
        error = (target - self.value + 180) % 360 - 180
        accel = self.kp * error - self.kd * self.velocity
        self.velocity += accel * dt
        self.value = (self.value + self.velocity * dt) % 360
        return self.value


# ─── R818 Process Manager ───────────────────────────────────────────────────

class R818Process:
    """Manages the r818_doa_hw process on the R818 via ADB."""

    REMOTE_BIN = "/oem/build/r818_doa_hw"
    ALSA_CMD = "arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw"

    def __init__(self):
        self._proc = None

    def start(self):
        """Kill demo_vtn and start hardware DOA on R818."""
        # Kill existing processes
        subprocess.run(
            ["adb", "shell", "killall demo_vtn r818_doa_hw arecord 2>/dev/null"],
            capture_output=True, timeout=5)
        time.sleep(1)

        # Start arecord | r818_doa_hw in background via ADB
        cmd = f"{self.ALSA_CMD} | {self.REMOTE_BIN}"
        self._proc = subprocess.Popen(
            ["adb", "shell", cmd],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        # Give it time to open ALSA and start streaming
        time.sleep(2)

        # Check it's actually running
        result = subprocess.run(
            ["adb", "shell", "ps | grep r818_doa_hw | grep -v grep"],
            capture_output=True, text=True, timeout=5)
        if "r818_doa_hw" not in result.stdout:
            raise RuntimeError("r818_doa_hw failed to start on R818")

    def stop(self):
        """Stop hardware DOA and restore demo_vtn."""
        subprocess.run(
            ["adb", "shell", "killall r818_doa_hw arecord 2>/dev/null"],
            capture_output=True, timeout=5)
        if self._proc:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=3)
            except Exception:
                pass

        # Restart demo_vtn
        subprocess.run(
            ["adb", "shell", "cd /oem/build && ./demo_vtn &"],
            capture_output=True, timeout=5)

    def is_alive(self):
        """Check if the R818 DOA process is still running."""
        if self._proc and self._proc.poll() is not None:
            return False
        result = subprocess.run(
            ["adb", "shell", "ps | grep r818_doa_hw | grep -v grep"],
            capture_output=True, text=True, timeout=5)
        return "r818_doa_hw" in result.stdout


# ─── DOADisplay (main orchestrator) ──────────────────────────────────────────

class DOADisplay:
    """Reads hardware DOA events from serial, PID-smooths, and animates."""

    OUTPUT_HZ = 30
    ANGLE_KP = 24.0
    POWER_KP = 12.0

    def __init__(self, log_mode=False):
        self._log_mode = log_mode
        self._running = True

        # Start hardware DOA on R818
        print("[DOA] Starting hardware DOA on R818...")
        self.r818 = R818Process()
        self.r818.start()
        print("[DOA] R818 DOA process running")

        # Connect serial
        print("[DOA] Connecting serial...")
        self.serial = SerialHandler(print_live=log_mode)
        print(f"[DOA] Serial connected on {self.serial.port_path}")

        if not log_mode:
            self.ui = TerminalUI()
        else:
            self.ui = None

        # PID controllers for smooth display
        self._angle_pid = AngularPD(kp=self.ANGLE_KP)
        self._power_pid = SmoothPD(kp=self.POWER_KP)
        self._last_high_angle = 0.0  # last HIGH-confidence target

        # Track event rate
        self._rate_window = []

    def _compute_confidence(self, power: float) -> float:
        """Map power level to a 0-1 confidence value."""
        if power <= 0:
            return 0.0
        db = 10 * math.log10(power)
        # Typical range: 50 dB (quiet) to 90 dB (loud)
        # Map to 0..1
        conf = (db - 50) / 40.0
        return max(0.0, min(1.0, conf))

    def _update_rate(self):
        """Track hardware DOA event rate."""
        now = time.time()
        self._rate_window.append(now)
        # Keep last 2 seconds
        cutoff = now - 2.0
        self._rate_window = [t for t in self._rate_window if t > cutoff]
        if len(self._rate_window) >= 2:
            span = self._rate_window[-1] - self._rate_window[0]
            if span > 0:
                return (len(self._rate_window) - 1) / span
        return 0.0

    def run(self):
        signal.signal(signal.SIGINT, self._handle_signal)
        signal.signal(signal.SIGTERM, self._handle_signal)

        if self._log_mode:
            print("[DOA] Log mode — listening for hardware DOA events (Ctrl+C to stop)\n")
            while self._running:
                time.sleep(0.1)
            return

        print("[DOA] Waiting for hardware DOA events...\n")
        time.sleep(0.5)

        interval = 1.0 / self.OUTPUT_HZ
        dt = interval
        last_count = 0
        hw_rate = 0.0

        while self._running:
            frame_start = time.time()

            hw_doa = self.serial.get_hw_doa()
            hw_count = self.serial.hw_doa_count

            # Track event rate
            new_event = hw_count > last_count
            if new_event:
                hw_rate = self._update_rate()
                last_count = hw_count

            if hw_doa:
                raw_angle = float(hw_doa["angle"])
                raw_power = float(hw_doa.get("power", 0))
                age = time.time() - hw_doa["ts"]

                # Push raw event to UI waveform (no PD filter)
                if self.ui and new_event:
                    self.ui.push_event(raw_angle, raw_power)

                # Confidence based on power level and event freshness
                conf = self._compute_confidence(raw_power)
                if age > 0.5:
                    conf *= max(0.0, 1.0 - (age - 0.5))

                # Only follow HIGH confidence, MED/LOW keeps settling to last HIGH
                if conf > 0.7:
                    self._last_high_angle = raw_angle
                smooth_angle = self._angle_pid.update(self._last_high_angle, dt)
                smooth_power = self._power_pid.update(raw_power, dt)
                smooth_power = max(0.0, smooth_power)
            else:
                smooth_angle = self._angle_pid.value
                smooth_power = 0.0
                conf = 0.0

            self.ui.draw(
                doa_deg=smooth_angle,
                confidence=conf,
                power=smooth_power,
                hw_rate=hw_rate,
                hw_count=hw_count,
            )

            elapsed = time.time() - frame_start
            sleep_time = interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
            dt = time.time() - frame_start

    def _handle_signal(self, sig, frame):
        self._running = False

    def close(self):
        if self.ui:
            self.ui.cleanup()
        print("[DOA] Shutting down...")
        print("[DOA] Stopping R818 DOA and restoring demo_vtn...")
        self.r818.stop()
        self.serial.close()
        print("[DOA] Clean exit.")


# ─── Main ────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="R818 DOA — Hardware Mode")
    parser.add_argument("--log", action="store_true",
                        help="Log mode: disable UI, print all serial events")
    args = parser.parse_args()

    display = DOADisplay(log_mode=args.log)
    try:
        display.run()
    finally:
        display.close()


if __name__ == "__main__":
    main()
