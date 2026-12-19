#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SDK="${MAC_KERNEL_SDK:-}"

if [ -z "$SDK" ]; then
  if [ -d "$HERE/MacKernelSDK/Headers" ]; then
    SDK="$HERE/MacKernelSDK"
  elif [ -d "/tmp/MacKernelSDK/Headers" ]; then
    SDK="/tmp/MacKernelSDK"
  elif [ "${1:-}" = "--fetch-sdk" ]; then
    SDK="/tmp/MacKernelSDK"
    git clone --depth 1 https://github.com/acidanthera/MacKernelSDK.git "$SDK"
    git -C "$SDK" fetch --depth 1 origin a2ba595 || true
    git -C "$SDK" checkout a2ba595 || true
  fi
fi

if [ -z "$SDK" ] || [ ! -d "$SDK/Headers" ]; then
  echo "缺少 MacKernelSDK：请设置 MAC_KERNEL_SDK=/path/to/MacKernelSDK 或传入 --fetch-sdk" >&2
  exit 1
fi

RES="$(clang -print-resource-dir)"
WORK="$(mktemp -d "${TMPDIR:-/tmp}/hpecwake-build.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT

FLAGS=(
  -arch x86_64
  -mmacosx-version-min=10.11
  -mkernel
  -fapple-kext
  -Os
  -fno-common
  -fno-builtin
  -fno-stack-protector
  -nostdinc
  -DKERNEL
  -DKERNEL_PRIVATE
  -DDRIVER_PRIVATE
  -D__APPLE_API_PRIVATE
  -I"$SDK/Headers"
  -isystem "$RES/include"
)

clang++ "${FLAGS[@]}" \
  -std=c++14 \
  -Wall -Wextra -Werror -Wno-macro-redefined \
  -Wframe-larger-than=1024 \
  -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit \
  -Wno-deprecated-declarations -Wno-inconsistent-missing-override \
  -c "$HERE/HPECWake.cpp" -o "$WORK/HPECWake.o"

clang "${FLAGS[@]}" -c "$HERE/kmod.c" -o "$WORK/kmod.o"

OUT_DIR="${OUT_DIR:-$HERE/build}"
KEXT="$OUT_DIR/HPECWake.kext"
rm -rf "$KEXT"
mkdir -p "$KEXT/Contents/MacOS"
cp "$HERE/Info.plist" "$KEXT/Contents/Info.plist"
plutil -lint "$KEXT/Contents/Info.plist"

clang++ -arch x86_64 -mmacosx-version-min=10.11 -nostdlib -Wl,-kext,-export_dynamic \
  -o "$KEXT/Contents/MacOS/HPECWake" \
  "$WORK/HPECWake.o" "$WORK/kmod.o" \
  -L"$SDK/Library/x86_64" -lkmodc++ -lkmod "$RES/lib/darwin/libclang_rt.cc_kext.a"

codesign --force --sign - "$KEXT"
dwarfdump --uuid "$KEXT/Contents/MacOS/HPECWake"
shasum -a 256 "$KEXT/Contents/MacOS/HPECWake"
echo "Built: $KEXT"
