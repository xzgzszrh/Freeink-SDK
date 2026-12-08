#!/bin/sh
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-haptic.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
if [ "${1:-all}" = all ] || [ "${1:-all}" = plus ]; then
  "${CXX:-c++}" -std=c++20 -fno-exceptions -fno-rtti -Wall -Wextra -Werror -Wno-unused-parameter \
    -DFREEINK_DEVICE_METALIO_EINK4PLUS=1 \
    -Iplus_stubs -Istubs -I../../../InputManager/test/host/metalio_stubs \
    -I../../include -I../../../BoardConfig/include -I../../../BoardMetalioPlus/include \
    test_haptic_plus.cpp ../../src/HapticManager.cpp ../../src/HapticCutoff.cpp ../../../BoardMetalioPlus/src/MetalioPlusBoard.cpp \
    -o "$BUILD_DIR/plus"
  "$BUILD_DIR/plus"
fi
if [ "${1:-all}" = plus ]; then exit 0; fi
for mode in enabled disabled absent; do
  case "$mode" in
    enabled) FLAGS="-DFREEINK_DEVICE_METALIO_EINK4=1" ;;
    disabled) FLAGS="-DFREEINK_DEVICE_METALIO_EINK4=1 -DFREEINK_CAP_HAPTIC=0" ;;
    absent) FLAGS="-DFREEINK_DEVICE_X4=1" ;;
  esac
  "${CXX:-c++}" -std=c++17 -fno-exceptions -fno-rtti -DCONFIG_IDF_TARGET_ESP32S3=1 -Wall -Wextra -Werror -Wno-unused-parameter $FLAGS \
    -Istubs -I../../../InputManager/test/host/metalio_stubs \
    -I../../include -I../../../BoardConfig/include -I../../../InputManager/include \
    test_haptic.cpp ../../src/HapticManager.cpp ../../src/HapticCutoff.cpp ../../../InputManager/src/InputManager.cpp -o "$BUILD_DIR/$mode"
  "$BUILD_DIR/$mode"
  if [ "$mode" = enabled ]; then "$BUILD_DIR/$mode" mutex-fail; fi
done
