# R818 Real-Time Direction of Arrival (DOA) System                                            

Real-time sound source localization using an iFLYTEK R818 6-microphone circular array connected to a Raspberry Pi 5. The R818 SoC captures all 6 microphones simultaneously and computes DOA via delay-and-sum beamforming, streaming angle + power to the Pi over UART at 30Hz. The Pi displays a PID-smoothed animated polar plot.

## Hardware Setup

### Devices

| Device         | SoC                         | Architecture | OS                          |
| -------------- | --------------------------- | ------------ | --------------------------- |
| Raspberry Pi 5 | BCM2712 (Cortex-A76)        | aarch64      | Raspberry Pi OS             |
| iFLYTEK R818   | Allwinner R818 (Cortex-A53) | aarch64      | Tina Linux 4.9 (glibc 2.23) |

### Connections

```
Pi 5 ──USB──> R818 (audio capture + ADB access)
Pi 5 ──UART─> R818 (serial protocol: /dev/ttyUSB1 <-> /dev/ttyS2, 115200 baud)
```

- **USB Audio**: R818 presents as `XFM-DP-V0.0.18` USB audio device (1 mono channel, 16kHz, beamformed by demo_vtn)
- **UART Serial**: Bidirectional protocol for handshake, beam selection, and event reporting
- **ADB**: Android Debug Bridge for filesystem access, binary deployment, and debugging

### Microphone Array

6 omnidirectional MEMS microphones in a circular arrangement:

```
        Mic 1 (60°)
  Mic 0 (0°)     Mic 2 (120°)
                ● center
  Mic 5 (300°)    Mic 3 (180°)
        Mic 4 (240°)
```

- **Array radius**: ~32.5mm
- **ADC**: Dual AC107, 8 channels total (ch 1-6 = mics, ch 7-8 = reference)
- **Sample rate**: 16kHz, S16_LE

## R818 Audio Architecture

The R818 has three ALSA sound cards:

| Card | Name             | Purpose            | Channels             |
| ---- | ---------------- | ------------------ | -------------------- |
| 0    | audiocodec       | Internal SoC codec | capture + playback   |
| 1    | sndac107 (AC107) | Mic array ADC      | 8-ch capture         |
| 2    | UAC1_Gadget      | USB Audio to Pi    | 1-ch playback (mono) |

The AC107 ADC captures all 8 channels at 16kHz. Each channel has independent Digital Volume (0-255, default 160) and PGA Gain (0-31 dB, default 30 dB).

The UAC1 gadget sends a single beamformed channel over USB to the Pi. The beam selection is controlled by `demo_vtn` via the CAE engine.

## DOA Architecture

```
R818: arecord (8-ch ALSA) ──pipe──> r818_doa_hw ──UART──> Pi: r818_doa.py (display)
```

### R818-side — `r818_doa_hw.c`

Runs on the R818 SoC. Captures all 6 microphones simultaneously via ALSA, computes DOA using delay-and-sum beamforming, and sends results over UART.

**Pipeline:**
1. Capture all 8 channels simultaneously via `arecord` pipe
2. Deinterleave channels 0-5 (6 mics)
3. Noise gate (threshold 200)
4. For each of 72 steering directions (5° resolution):
   - Compute delay-and-sum with precomputed fractional-sample delays
   - Linear interpolation for sub-sample accuracy
   - Sum squared beamformed output = steered response power
5. Accumulate power across frames, output at 30Hz
6. Send DOA angle + power over UART as protocol-compatible JSON

**Beamforming math:**
```
For direction θ, mic m at angle α_m on circle of radius r:
  delay_m = (r / c) × cos(θ - α_m) × fs   [samples]

Beamformed signal:
  b(n) = Σ_m  x_m(n - delay_m)    [linear interpolation for fractional delays]

Steered response power:
  P(θ) = (1/N) × Σ_n  b(n)²
```

Max delay across array: `2r/c × fs = 2×0.0325/343 × 16000 ≈ 3.03 samples`

### Pi-side — `r818_doa.py`

Manages the full lifecycle: starts `r818_doa_hw` on the R818 via ADB, reads DOA events from UART, and displays an animated polar plot.

**Components:**
- **R818Process**: Starts/stops `r818_doa_hw` via ADB (kills `demo_vtn` on start, restores it on exit)
- **SerialHandler**: Threaded UART reader, parses 0xA5 protocol frames, extracts angle + power
- **DOADisplay**: 30Hz render loop with PID-smoothed angle tracking
- **TerminalUI**: Full-screen ANSI polar plot showing DOA arrow and degree ticks

**PID smoothing:** Critically-damped spring-damper (AngularPD, kp=8.0) handles 0°/360° wraparound for smooth angle animation at 30Hz from ~10Hz hardware events.

## Serial Protocol

### Frame Format

```
Byte  Field         Description
[0]   0xA5          Sync byte
[1]   0x01          User ID (fixed)
[2]   msg_type      Message type
[3:5] length        Payload length (uint16, little-endian)
[5:7] msg_id        Message ID (uint16, little-endian)
[7..] payload       JSON string (for types 0x04, 0x05)
[last] checksum     (~sum(bytes[0..last-1]) + 1) & 0xFF
```

### Message Types

| Type | Name      | Direction | Description                                        |
| ---- | --------- | --------- | -------------------------------------------------- |
| 0x01 | HANDSHAKE | R818 → Pi | Sent on power-up; Pi must ACK to enter normal mode |
| 0x04 | DEVICE    | R818 → Pi | JSON payload with AIUI events (wake word, DOA)     |
| 0x05 | HOST      | Pi → R818 | JSON commands (manual_wakeup, switch_mic, setting) |
| 0xFF | ACK       | Both      | Acknowledgment (payload: `A5 00 00 00`)            |

### AIUI Event Format (type 0x04)

Wake word / DOA event:
```json
{
  "type": "aiui_event",
  "content": {
    "eventType": 4,
    "arg1": 3,
    "info": {
      "ivw": {
        "angle": 180,
        "power": 12342435,
        "beam": 3,
        "channel": 5,
        "CMScore": 132
      }
    }
  }
}
```

### Host Commands (type 0x05)

| Command                                         | Description            | Response                                                     |
| ----------------------------------------------- | ---------------------- | ------------------------------------------------------------ |
| `{"type":"manual_wakeup","content":{"beam":N}}` | Force wake on beam N   | `{"code":0,"content":"beam changed","type":"manual_wakeup"}` |
| `{"type":"switch_mic","content":{"beam":N}}`    | Switch active beam     | ACK                                                          |
| `{"type":"setting","content":{...}}`            | Modify `user_cfg.ini`  | ACK                                                          |
| `{"type":"verison"}`                            | Query firmware version | Version string                                               |

Note: AIUI configuration commands (set_params, continuous DOA modes) are ignored by the R818 firmware. The firmware only supports the commands listed in the protocol manual.

## R818 Firmware Details

### On-Device Files

```
/oem/build/
├── demo_vtn          # Main AIUI binary (3.3MB, statically linked)
├── demo -> demo_vtn  # Symlink
├── demo.log          # Runtime log
├── user_cfg.ini      # System config
├── wakeupCron.sh     # Watchdog (restarts demo if crashed)
├── r818_doa_hw       # Custom DOA binary (deployed from Pi)
└── vtn/
    ├── vtn.ini       # Voice engine config
    ├── res.bin        # Wake word model (779KB)
    └── libs/
        ├── libvtn_mic6_circle.so  # Circle array DSP (9.3MB)
        ├── libvtn_mic6.so         # Linear 6-mic DSP
        ├── libvtn_mic4.so         # 4-mic DSP
        └── libvtn_mic1_tel.so     # Single-mic DSP
```

### Configuration Files

**user_cfg.ini:**
```ini
[common]
debug = 0
[system]
mic_vol = 30
output_vol = 4
ref_vol = 30
[vtn]
beam = 4
log = 0
path = vtn/vtn.ini
version = mic6_circle
```

**vtn/vtn.ini:**
```ini
[auth]
appid = 5c9a922c
[cae]
cae_enable = 1
beam = 1
input_audio_unit = 2
[ivw]
ivw_enable = 1
res_path = vtn/res.bin
[gender]
gender_enable = 0
[vpr]
vpr_enable = 0
```

### demo_vtn Internals

The 3.3MB binary statically embeds the AIUI framework. Key symbols found via `strings`:

- **CAE functions**: `CAENew`, `CAEAudioWrite`, `CAEGetFrameSize`, `CAESetRealBeam`, `CAESetShowLog`, `CAEDestroy` — loaded via `dlopen` from `libvtn_mic6_circle.so`
- **IVW functions**: `IvwAudio`, `writeIVWAudio`, `onIvwAudio`, `onWakeupInfo`
- **UART**: Uses `QSerialPort` (Qt), opens `/dev/ttyS2`
- **Config**: Reads `aiui.cfg`, `aiui.uart`, `aiui.vtn`

The VTN DSP library (`libvtn_mic6_circle.so`) exports only obfuscated symbols (`VTN*` prefix). No public headers exist for direct CAE access. The SDK's `libaiui.so` only exists for x64, not arm64.

### AIUI SDK Reference

SDK location (USB drive): `/media/shirox/CC63-D90A/SR2.2-HR1.1.3_line/SR2.2-HR1.1.3_line_vad/offline_mic/`

**Key constants from AIUIConstant.h:**

| Constant              | Value | Description                                      |
| --------------------- | ----- | ------------------------------------------------ |
| EVENT_WAKEUP          | 4     | Wake event with angle/beam/power/channel/CMScore |
| EVENT_SLEEP           | 5     | Timeout or forced sleep                          |
| EVENT_VAD             | 6     | Voice Activity Detection                         |
| EVENT_AUDIO           | 9     | Raw 16kHz audio output                           |
| CMD_WAKEUP            | 7     | Force wake on beam (arg1)                        |
| CMD_RESET_WAKEUP      | 8     | Return to listening state                        |
| CMD_SET_BEAM          | 9     | Set beamforming direction                        |
| CMD_START_THROW_AUDIO | 18    | Start audio event streaming                      |
| CMD_SET_CAE_PARAMS    | 26    | Dynamic CAE parameter update                     |
| KEY_WAKEUP_MODE       | —     | "ivw" (wake word), "cae" (array), "off"          |

## Building and Running

### Prerequisites

```bash
# Pi packages
sudo apt install gcc python3-serial

# Verify R818 connection
adb devices        # Should show R818
ls /dev/ttyUSB*     # Should show serial port
```

### Run DOA (normal usage)

`r818_doa.py` handles everything: starts the hardware DOA on the R818, reads serial, displays the polar plot, and restores `demo_vtn` on exit.

```bash
# Full UI mode (animated polar plot)
python3 r818_doa.py

# Log mode (no UI, print raw DOA events as JSON)
python3 r818_doa.py --log
```

### Build r818_doa_hw (after editing C source)

```bash
# Build (static aarch64 binary, ~707KB)
./build_r818_doa.sh

# Build and deploy to R818
./build_r818_doa.sh --deploy
```

### Run r818_doa_hw manually (without Pi display)

```bash
# Run on R818 with UART output
adb shell 'killall demo_vtn; sleep 1; \
  arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | \
  /oem/build/r818_doa_hw'

# Run in log mode (DOA to stderr, no UART)
adb shell 'killall demo_vtn; sleep 1; \
  arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | \
  /oem/build/r818_doa_hw --log'

# Restore original firmware
adb shell 'killall r818_doa_hw arecord 2>/dev/null; \
  cd /oem/build && ./demo_vtn &'
```

### Build Notes

- R818 runs glibc 2.23; Pi's GCC 14.2 produces binaries requiring glibc 2.34
- **Solution**: `gcc -static` produces a fully self-contained binary with no runtime dependencies
- ALSA library dependency avoided by piping audio from `arecord` via stdin
- musl cross-compiler (musl.cc) is x86-only and cannot run on the arm64 Pi

### Serial Monitor (debugging)

```bash
python3 r818_serial_monitor.py
```

### USB Power Cycle (recovery)

```bash
python3 r818_reboot.py           # Reboot and wait for handshake
python3 r818_reboot.py --quick   # Reboot without handshake wait
python3 r818_reboot.py --force   # Force reboot even if already alive
```

## Configuration Reference

### r818_doa.py Parameters

| Parameter              | Default | Description                               |
| ---------------------- | ------- | ----------------------------------------- |
| `DOADisplay.OUTPUT_HZ` | 30      | Display refresh rate                      |
| `DOADisplay.ANGLE_KP`  | 8.0     | PD controller stiffness (DOA angle)       |
| `DOADisplay.POWER_KP`  | 12.0    | PD controller stiffness (power smoothing) |

### r818_doa_hw.c Parameters

| Macro            | Default    | Description                 |
| ---------------- | ---------- | --------------------------- |
| `ARRAY_RADIUS`   | 0.0325 m   | Mic array radius (32.5mm)   |
| `DOA_STEP`       | 5°         | Angular scan resolution     |
| `FRAME_MS`       | 30 ms      | Audio frame duration        |
| `OUTPUT_RATE_HZ` | 30         | DOA output rate             |
| `GATE_THRESHOLD` | 200        | Sample noise gate amplitude |
| `SPEED_OF_SOUND` | 343 m/s    | Acoustic propagation speed  |
| `UART_DEVICE`    | /dev/ttyS2 | R818 serial port            |

## Project Files

```
workspace/
├── r818_doa.py              # Pi-side display (manages R818 process + serial + polar plot)
├── r818_doa_hw.c            # R818-side hardware DOA (C source)
├── r818_doa_hw              # Compiled static binary (707KB)
├── build_r818_doa.sh        # Build/deploy script for r818_doa_hw
├── r818_serial_monitor.py   # Serial protocol debugger
├── r818_reboot.py           # USB power cycle utility
├── generate_wake_word.py    # Kokoro TTS wake word generator
├── logs/
│   └── r818_events.jsonl    # Runtime event log
└── README.md                # This file
```

## Firmware Images

Available on USB drive (`/media/shirox/CC63-D90A/`):

| Image                                            | Size  | Description                      |
| ------------------------------------------------ | ----- | -------------------------------- |
| `tina_r818-evb1_uart2_220727_mic6_circle.img`    | 79MB  | Circular 6-mic (newest, current) |
| `tina_r818-evb1_uart2_220727_mic6.img`           | 79MB  | Linear 6-mic                     |
| `tina_r818-evb1_uart2_220401_mic6_circle_se.img` | 134MB | Circular + Sound Enhancement     |
| `tina_r818-evb1_uart2_220331_mic6_circle.img`    | 131MB | Circular (older)                 |

Firmware can be flashed via the PhoenixSuit tool (Windows) or updated via ADB per the user manual.

## Documentation Sources

- Protocol manual: `麦克风资料包/3_协议手册-R818降噪板.pdf`
- User manual: `麦克风资料包/2_使用手册-R818降噪板.pdf` (includes firmware upgrade via flash tool or ADB)
- AIUI SDK headers: `offline_mic/include/aiui/` (AIUI.h, AIUIConstant.h, AIUIType.h)
- Sample code: `offline_mic/samples/offline_command_sample/` (serial handling, offline ASR)
