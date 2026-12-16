#!/bin/bash
# Build the armhf st-flash / st-info that the bridge payload ships in
# usr/local/lib/stlink-h5/ (issue #232). Run ON THE PI, not on the dev box:
#
#   build_stlink_h5.sh <stlink-source-dir> <output-dir>
#
# Why a hand build: the packaged stlink 1.8.0 reports chipid 0x000 for an
# STM32H5; support landed later on stlink `develop`. The shipped binaries are
# from commit 60985a117f763c0308c28853e20c265286b3202f.
#
# Plain gcc, no cmake, because the Pi has gcc but not cmake. Needs the libusb-1.0
# HEADERS (only the runtime is installed): `apt-get download libusb-1.0-0-dev`,
# `dpkg -x` it somewhere, and point LIBUSB_INC at its usr/include. The source's
# inc/version.h must exist (cmake generates it; copy it from any cmake build).
set -euo pipefail
SRC="$(cd "$1" && pwd)"; mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
CHIPS=/usr/local/lib/stlink-h5/chips   # compiled in; must match the payload path
: "${LIBUSB_INC:=/usr/include}"
USB_SO="$(ls /usr/lib/arm-linux-gnueabihf/libusb-1.0.so.0)"
cd "${SRC}"
FLAGS=(-O1 -s -w -D_GNU_SOURCE -D_DEFAULT_SOURCE
    -DSTLINK_HAVE_SYS_MMAN_H=1 -DSTLINK_HAVE_SYS_TIME_H=1 -DSTLINK_HAVE_UNISTD_H=1
    -DSTLINK_HAVE_DIRENT_H=1 -DHAVE_SYS_MMAN_H=1 -DHAVE_SYS_TIME_H=1
    -DHAVE_UNISTD_H=1 -DHAVE_DIRENT_H=1 "-DSTLINK_CHIPS_DIR=\"${CHIPS}\""
    -Iinc -Isrc -Isrc/stlink-lib -Isrc/st-flash
    "-I${LIBUSB_INC}/libusb-1.0" "-I${LIBUSB_INC}")
gcc "${FLAGS[@]}" src/st-info/info.c src/stlink-lib/*.c "${USB_SO}" -lpthread -o "${OUT}/st-info"
gcc "${FLAGS[@]}" src/st-flash/flash.c src/st-flash/flash_opts.c src/stlink-lib/*.c \
    "${USB_SO}" -lpthread -o "${OUT}/st-flash"
ls -la "${OUT}"
