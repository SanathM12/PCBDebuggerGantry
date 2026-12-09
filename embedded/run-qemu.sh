#!/bin/sh
# Boot the PCB Debugger Buildroot image in QEMU.
#
# The emulated machine matches a Raspberry Pi Zero 2 W: a 4-core Cortex-A53
# with 512 MB of RAM. The real Arduino Uno is passed through over USB and
# shows up as /dev/ttyACM0 inside the guest. A folder of KiCad boards is
# shared read-only and mounted at /mnt/boards by S50boards.
#
# Usage:
#   embedded/run-qemu.sh [folder-with-kicad-boards]
#
# Environment overrides:
#   BR_OUTPUT  Buildroot output folder (default ~/Desktop/EmbeddedLinux/output)
#   UNO_VID    USB vendor ID of the Uno  (default 2341, genuine Arduino;
#              use 1a86 for a CH340 clone)
#   UNO_PID    USB product ID of the Uno (default 0043, Uno R3;
#              use 7523 for a CH340 clone)
#   NO_USB=1   Boot without USB passthrough (no gantry attached)
#
# Log in as root (password: pcb). Power off with `poweroff`, or press
# Ctrl+A then X to quit QEMU at once.

set -eu

REPO="$(cd "$(dirname "$0")/.." && pwd)"
IMAGES="${BR_OUTPUT:-$HOME/Desktop/EmbeddedLinux/output}/images"
UNO_VID="${UNO_VID:-2341}"
UNO_PID="${UNO_PID:-0043}"

# Board folder: the argument, else the folder named in pcb_path.txt, else ~/Desktop.
if [ $# -ge 1 ]; then
    BOARDS="$1"
elif [ -f "$REPO/pcb_path.txt" ]; then
    BOARDS="$(dirname "$(head -n 1 "$REPO/pcb_path.txt")")"
else
    BOARDS="$HOME/Desktop"
fi

for f in "$IMAGES/Image" "$IMAGES/rootfs.ext4"; do
    [ -e "$f" ] || { echo "Missing $f: build the image first." >&2; exit 1; }
done
[ -d "$BOARDS" ] || { echo "Board folder not found: $BOARDS" >&2; exit 1; }

USB_ARGS="-device qemu-xhci,id=xhci"
if [ "${NO_USB:-0}" != "1" ]; then
    if ! lsusb -d "$UNO_VID:$UNO_PID" >/dev/null 2>&1; then
        echo "Note: no USB device $UNO_VID:$UNO_PID found yet." >&2
        echo "      QEMU will attach it when it is plugged in." >&2
    fi
    USB_ARGS="$USB_ARGS -device usb-host,bus=xhci.0,vendorid=0x$UNO_VID,productid=0x$UNO_PID"
fi

echo "Boards folder: $BOARDS  ->  /mnt/boards in the guest"
echo "Quit QEMU at any time with Ctrl+A then X."

# USB_ARGS is intentionally unquoted so it splits into separate arguments.
# shellcheck disable=SC2086
exec qemu-system-aarch64 \
    -M virt -cpu cortex-a53 -smp 4 -m 512M -nographic \
    -kernel "$IMAGES/Image" \
    -append "root=/dev/vda rootwait console=ttyAMA0" \
    -drive file="$IMAGES/rootfs.ext4",if=none,format=raw,id=hd0 \
    -device virtio-blk-device,drive=hd0 \
    -netdev user,id=net0 -device virtio-net-device,netdev=net0 \
    $USB_ARGS \
    -virtfs local,path="$BOARDS",mount_tag=boards,security_model=none,readonly=on
