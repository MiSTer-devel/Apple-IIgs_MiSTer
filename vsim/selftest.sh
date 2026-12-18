#!/bin/bash
# Automated Apple IIgs Built-In ROM 01 & ROM 03 Diagnostic Self-Test Suite
# Boots both ROM 01 (256 KB stock motherboard Fast RAM) and ROM 03 (1 MB stock
# motherboard Fast RAM) with Command+Option+Control+Reset held and verifies
# every built-in diagnostic test passes through "System Good", plus verifies
# Mega II legacy $C041[2:0] / $C046 / $C048 AN3-edge interrupt latches.

set -euo pipefail

cd "$(dirname "$0")"

if [ ! -x "./obj_dir/Vemu" ]; then
    echo "Building Vemu..."
    make
fi

FAILED=0
TMPDIR_ST="$(mktemp -d /tmp/iigs_selftest.XXXXXX)"
trap 'rm -rf "$TMPDIR_ST"' EXIT

echo "=== Running Apple IIgs Built-In Diagnostic Self-Tests (ROM 01 & ROM 03 in parallel) ==="

./obj_dir/Vemu --rom 1 --ram 256k --selftest --headless --quiet --no-trace --no-cpu-log --fixed-time \
    --stop-on-text "System Good" --stop-at-frame 4500 > "$TMPDIR_ST/rom1.log" 2>&1 &
PID_ROM1=$!

./obj_dir/Vemu --rom 3 --ram 1m --selftest --headless --quiet --no-trace --no-cpu-log --fixed-time \
    --stop-on-text "System Good" --stop-at-frame 12500 > "$TMPDIR_ST/rom3.log" 2>&1 &
PID_ROM3=$!

# Assemble a 2-block Slot 7 boot image verifying Mega II $C041[2:0], $C046 clear-on-read & $C048 CLRXYINT
python3 - "$TMPDIR_ST/m2_an3_irq.po" <<'PY'
import pathlib, sys
code = bytes([
    0x01, 0x78, 0x18, 0xFB, 0xE2, 0x30,
    0xA9, 0x00, 0x8D, 0x5E, 0xC0,
    0xAD, 0x48, 0xC0,
    0xA9, 0x07, 0x8D, 0x41, 0xC0,
    0xAD, 0x41, 0xC0, 0xC9, 0x07, 0xD0, 0x00,
    0xAD, 0x46, 0xC0, 0x29, 0x27, 0xC9, 0x00, 0xD0, 0x00,
    0x8D, 0x5F, 0xC0,
    0xAD, 0x46, 0xC0, 0x29, 0x27, 0xC9, 0x21, 0xD0, 0x00,
    0xAD, 0x46, 0xC0, 0x29, 0x27, 0xC9, 0x20, 0xD0, 0x00,
    0x8D, 0x5E, 0xC0,
    0xAD, 0x48, 0xC0,
    0xAD, 0x46, 0xC0, 0x29, 0x27, 0xC9, 0x00, 0xD0, 0x00,
    0xA9, 0xCD, 0x8D, 0x00, 0x04,
    0xA9, 0xB2, 0x8D, 0x01, 0x04,
    0xA9, 0xCF, 0x8D, 0x02, 0x04,
    0xA9, 0xCB, 0x8D, 0x03, 0x04,
    0x80, 0xFE,
])
buf = bytearray(1024)
buf[:len(code)] = code
fail_off = len(code)
fail_code = bytes([0xA9, 0xC6, 0x8D, 0x00, 0x04, 0x80, 0xFE])
buf[fail_off:fail_off+len(fail_code)] = fail_code
i = 1
while i < fail_off:
    if buf[i] == 0xD0:
        buf[i + 1] = (fail_off - (i + 2)) & 0xFF
        i += 2
    elif buf[i] in (0x78, 0x18, 0xFB): i += 1
    elif buf[i] in (0xE2, 0xA9, 0xC9, 0x29, 0x80): i += 2
    elif buf[i] in (0x8D, 0xAD): i += 3
    else: raise RuntimeError(hex(buf[i]))
pathlib.Path(sys.argv[1]).write_bytes(buf)
PY

if ./obj_dir/Vemu --rom 3 --disk "$TMPDIR_ST/m2_an3_irq.po" --headless --no-trace --no-cpu-log --fixed-time \
    --stop-on-text "M2OK" --stop-at-frame 90 > "$TMPDIR_ST/m2.log" 2>&1; then
    echo "  PASS: Mega II \$C041[2:0] / \$C046 clear-on-read / \$C048 CLRXYINT AN3-edge IRQ"
else
    echo "  FAIL: Mega II \$C041[2:0] / \$C046 / \$C048 AN3-edge IRQ"
    cat "$TMPDIR_ST/m2.log"
    FAILED=1
fi

if wait "$PID_ROM1"; then
    grep "Matched --stop-on-text" "$TMPDIR_ST/rom1.log" | sed 's/^/  PASS [ROM 01]: /'
else
    echo "  FAIL: ROM 01 built-in diagnostic self-test"
    tail -n 35 "$TMPDIR_ST/rom1.log"
    FAILED=1
fi

if wait "$PID_ROM3"; then
    grep "Matched --stop-on-text" "$TMPDIR_ST/rom3.log" | sed 's/^/  PASS [ROM 03]: /'
else
    echo "  FAIL: ROM 03 built-in diagnostic self-test"
    tail -n 35 "$TMPDIR_ST/rom3.log"
    FAILED=1
fi

exit "$FAILED"
