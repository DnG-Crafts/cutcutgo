#!/bin/bash
# Command-line build of cutcutgo for the Cricut Explore Air 2 (PIC24FJ128GB106, board HLM-84-102),
# to run under its bootloader (cutcutgo-bl, explore_air2/).
# Usage (Git Bash):  ./build_ea2.sh   ->  build_ea2/cutcutgo_ea2.uf2 (copy it onto the bootloader drive)
# The Explore Air 2 shares the Explore 3 code (BOARD_MAKER3 + BOARD_EXPLORE3); BOARD_EA2 selects its
# PIC24 hardware layer (ea2/, config/ea2/, hal/*_ea2.c). The machine's second chip needs its own firmware
# too: it is in cutcutgo-bl and is programmed together with the bootloader.
# Needs XC16 (v2.10 tested); override its location with XC16_DIR.
set -euo pipefail

XC16="${XC16_DIR:-/c/Program Files/Microchip/xc16/v2.10}"
CC="$XC16/bin/xc16-gcc"
B2H="$XC16/bin/xc16-bin2hex"

ROOT="$(cd "$(dirname "$0")" && pwd)"
SRC="$ROOT/cutcutgo.X/src"
OUT="$ROOT/build_ea2"
NAME="cutcutgo_ea2"
mkdir -p "$OUT/obj"

# Linker script: code from 0x2000, with the jump table the bootloader's interrupt vectors point to.
python -I "$ROOT/tools/make_ea2_ld.py" "$(cygpath -m "$XC16/support/PIC24F/gld/p24FJ128GB106.gld")" "$(cygpath -m "$OUT/app.gld")"

CFLAGS=(-mcpu=24FJ128GB106 -O1 -std=gnu99 -Wall -Wno-unused-variable
        -mlarge-data -ffunction-sections -fdata-sections
        -DBOARD_MAKER3 -DBOARD_EXPLORE3 -DBOARD_EA2 -DBLOCK_BUFFER_SIZE=16
        -I"$SRC" -I"$SRC/config/ea2" -Werror-implicit-function-declaration)

SRCS=(
  grbl/grbl/settings.c grbl/grbl/gcode.c grbl/grbl/coolant_control.c grbl/grbl/jog.c
  grbl/grbl/print.c grbl/grbl/motion_control.c grbl/grbl/protocol.c
  grbl/grbl/spindle_control.c grbl/grbl/serial.c grbl/grbl/planner.c grbl/grbl/system.c
  grbl/grbl/stepper.c grbl/grbl/nuts_bolts.c grbl/grbl/main.c grbl/grbl/report.c
  grbl/grbl/eeprom.c grbl/grbl/limits.c grbl/grbl/probe.c
  hal/bluetooth_ea2.c hal/motor_ea2.c hal/ea2_u101.c hal/timer.c hal/led.c hal/watchdog.c hal/button.c
  ea2/app_ea2.c reset.c
)

OBJS=()
cd "$SRC"
for s in "${SRCS[@]}"; do
  o="$OUT/obj/$(echo "$s" | tr '/' '_').o"
  echo "CC  $s"
  "$CC" "${CFLAGS[@]}" -c "$s" -o "$o"
  OBJS+=("$o")
done

ELF="$OUT/$NAME.elf"; rm -f "$ELF"
echo "LD  $ELF"
cd "$OUT"
"$CC" -mcpu=24FJ128GB106 -o "$NAME.elf" "${OBJS[@]/#$OUT\//}" \
  -Wl,--script="$(cygpath -m "$OUT/app.gld")",--heap=0,--no-ivt,--gc-sections,-Map="$NAME.map",--report-mem \
  2>&1 | grep -v "^Info" || true
[ -f "$NAME.elf" ] || { echo "link failed"; exit 1; }
"$B2H" "$NAME.elf"
python -I "$ROOT/tools/hex2uf2.py" --ea2 "$NAME.hex" "$NAME.uf2"
ls -la "$NAME.hex" "$NAME.uf2"
