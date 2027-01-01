#!/bin/sh
# Host test of the PocketStation emulation with a real BIOS (not in the repo).
#   sh tests/pocketstation/run.sh BIOS.bin CARD.mcr
# Boots the BIOS, sends memory card commands (58h, 53h, reads, a write) the way
# Core 1 does on the device and prints the LCD. The card file is not changed.
set -e
if [ $# -ne 2 ]; then
    echo "usage: $0 BIOS.bin CARD.mcr" >&2
    exit 2
fi
root=$(cd "$(dirname "$0")/../.." && pwd)
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
${CC:-cc} ${CFLAGS:--O2 -g -fsanitize=address,undefined} -Wall -Wextra -I"$root/src/pocketstation" \
    "$root/tests/pocketstation/test_pks.c" "$root/src/pocketstation/pks.c" -o "$out/test_pks"
"$out/test_pks" "$1" "$2"
