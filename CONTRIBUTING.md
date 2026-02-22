# Contributing to R818 DOA

Thank you for your interest in contributing! This guide will help you get started.

## Prerequisites

- **Raspberry Pi 5** running Raspberry Pi OS (aarch64)
- **iFLYTEK R818** development board with 6-mic circular array
- **Python >= 3.11** with [uv](https://docs.astral.sh/uv/) package manager
- **GCC** (aarch64, for cross-compiling `r818_doa_hw.c` as a static binary)
- **ADB** (Android Debug Bridge) for R818 communication
- USB and UART connections between Pi and R818

## Getting Started

1. Fork the repository and clone your fork:
   ```bash
   git clone https://github.com/<your-username>/r818_doa.git
   cd r818_doa
   ```

2. Install dependencies:
   ```bash
   uv sync
   ```

3. Verify your R818 connection:
   ```bash
   adb devices        # Should list the R818
   ls /dev/ttyUSB*    # Should show the serial port
   ```

4. Run the system to confirm everything works:
   ```bash
   python3 r818_doa.py
   ```

## Development Workflow

### Pi-side (Python)

The main entry point is `r818_doa.py`. It manages the R818 process lifecycle, reads DOA events over serial, and renders the polar plot.

- Run with `python3 r818_doa.py` for the full UI
- Run with `python3 r818_doa.py --log` for raw JSON output (useful for debugging)

### R818-side (C)

The hardware DOA binary is `r818_doa_hw.c`. After editing:

```bash
# Build only
./build_r818_doa.sh

# Build and deploy to R818
./build_r818_doa.sh --deploy
```

The build script produces a statically-linked aarch64 binary (~707KB) to avoid glibc version conflicts with the R818's Tina Linux (glibc 2.23).

## Submitting Changes

### Bug Reports

- Use the [bug report template](https://github.com/yhbcode000/r818_doa/issues/new?template=bug_report.md)
- Include your hardware details (Pi model, R818 firmware version, serial port)
- Attach relevant logs (`r818_doa.py --log` output, `dmesg` for USB issues)

### Feature Requests

- Use the [feature request template](https://github.com/yhbcode000/r818_doa/issues/new?template=feature_request.md)
- Describe the use case and proposed solution

### Pull Requests

1. Create a feature branch from `main`:
   ```bash
   git checkout -b feature/your-feature
   ```

2. Make your changes and test on real hardware when possible

3. Push to your fork and open a PR against `main`

4. Fill in the PR template — especially the "Hardware Tested" section

## Code Style

- **Python**: Follow PEP 8. Keep modules self-contained where possible.
- **C**: Use the existing style in `r818_doa_hw.c` (K&R braces, `snake_case` names).

## License

By contributing, you agree that your contributions will be licensed under the [Apache License 2.0](LICENSE).
