#!/bin/sh
# macOS build of hanan_router for the KLayout Salt package, run on a Mac.
# Apple clang, one universal binary (arm64 + x86_64) for macOS 12 and later;
# it links only the system libc++ and libSystem, present on every Mac.
# Needs the Xcode command-line tools and boost headers (brew install boost).
# Routes match the Linux build exactly (the smoke suite's DEFs are identical).
# usage: klayout/salt/build_macos.sh [out]
set -e
here=$(cd "$(dirname "$0")/../.." && pwd)
out=${1:-$here/klayout/salt/build/darwin-universal/hanan_router}
mkdir -p "$(dirname "$out")"
inc=""
for b in /opt/homebrew/include /usr/local/include; do
  [ -f "$b/boost/config.hpp" ] && { inc="-I$b"; break; }
done
[ -n "$inc" ] || { echo "boost headers not found: brew install boost" >&2; exit 1; }
cd "$here"
clang++ -std=c++14 -O3 -ffast-math -funroll-loops -pthread -Iinclude $inc \
  -arch arm64 -arch x86_64 -mmacosx-version-min=12.0 -o "$out" src/*.cpp
strip "$out"
lipo -info "$out"
otool -L "$out"
