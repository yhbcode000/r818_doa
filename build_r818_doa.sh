#!/bin/bash
# Build and deploy r818_doa_hw to the R818 mic array board
set -e

SRC="/home/shirox/workspace/r818_doa_hw.c"
BIN="/home/shirox/workspace/r818_doa_hw"
REMOTE_DIR="/oem/build"

echo "[BUILD] Compiling r818_doa_hw (static aarch64 binary)..."
gcc -O2 -static -Wall -o "$BIN" "$SRC" -lm

echo "[BUILD] Built: $BIN ($(stat -c%s "$BIN") bytes)"
echo "[BUILD] $(file "$BIN" | cut -d: -f2)"

if [ "$1" = "--deploy" ] || [ "$1" = "-d" ]; then
    echo ""
    echo "[DEPLOY] Pushing to R818..."
    adb push "$BIN" "$REMOTE_DIR/r818_doa_hw"
    adb shell "chmod +x $REMOTE_DIR/r818_doa_hw"
    echo "[DEPLOY] Done."
    echo ""
    echo "To run on R818:"
    echo "  adb shell 'killall demo_vtn; sleep 1; arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | /oem/build/r818_doa_hw --log'"
    echo ""
    echo "To run with UART output (sends DOA to Pi via serial):"
    echo "  adb shell 'killall demo_vtn; sleep 1; arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | /oem/build/r818_doa_hw'"
    echo ""
    echo "To restore original firmware:"
    echo "  adb shell 'killall r818_doa_hw arecord 2>/dev/null; cd /oem/build && ./demo_vtn &'"
fi
