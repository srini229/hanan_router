#!/bin/sh
# Fully static x86-64 Linux build of hanan_router, for the KLayout Salt package.
#   musl          : built in an Alpine container, no libc dependency at all.
#   glibc (default): g++ -static on the host; also has no runtime dependency, since
#                    the router uses no NSS, locale or dlopen.
# No -march=native: the binary must run on any x86-64-v2 machine (2009 onwards).
# usage: klayout/salt/build_linux.sh [musl|glibc] [out]
set -e
here=$(cd "$(dirname "$0")/../.." && pwd)
kind=${1:-glibc}
out=${2:-$here/klayout/salt/build/linux-x86_64/hanan_router}
mkdir -p "$(dirname "$out")"
FLAGS="-std=c++14 -O3 -ffast-math -funroll-loops -pthread -march=x86-64-v2 -Iinclude"
case $kind in
musl)
  docker run --rm -v "$here:/src:ro" -v "$(dirname "$out"):/out" alpine:3.20 sh -ec "
    apk add --no-cache g++ boost-dev >/dev/null
    cd /src && g++ $FLAGS -static -o /out/$(basename "$out") src/*.cpp -Wl,--whole-archive -lpthread -Wl,--no-whole-archive
    chown $(id -u):$(id -g) /out/$(basename "$out")"
  ;;
glibc)
  cd "$here" && g++ $FLAGS -static -o "$out" src/*.cpp -Wl,--whole-archive -lpthread -Wl,--no-whole-archive
  ;;
*) echo "usage: $0 [musl|glibc] [out]"; exit 1;;
esac
strip "$out"
file "$out"
