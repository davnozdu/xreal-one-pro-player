#!/bin/sh
# Builds the private FFmpeg 6.1 that sits in /usrdata/opt/ffmpeg60 on the glasses.
# The stock library in the firmware is 6.0 without VP9 at all, and the first build we
# shipped had --disable-asm, i.e. no NEON: VP9 1080p decoded at 35 ms a frame instead of
# 25. This recipe is the one the player is measured against.
#
# Needs: zig (for the aarch64 cross compiler), an mbedtls prefix with headers and libs.
# Set MBEDTLS_PREFIX to it. Output lands in $PREFIX, which is copied to the device as
# /usrdata/opt/ffmpeg60.
set -e
SRC=${SRC:-ffmpeg-6.1.2}
PREFIX=${PREFIX:-/usrdata/opt/ffmpeg60}
MBEDTLS_PREFIX=${MBEDTLS_PREFIX:?set MBEDTLS_PREFIX to an mbedtls install}
CC=${CC:-zig cc -target aarch64-linux-gnu.2.17}

cd "$SRC"
./configure \
  --prefix="$PREFIX" --target-os=linux --arch=aarch64 --enable-cross-compile \
  --cc="$CC" --cxx="${CC% cc} c++" --ar='zig ar' --ranlib='zig ranlib' \
  --nm=llvm-nm --strip=llvm-strip \
  --enable-shared --disable-static --enable-pic --disable-doc --enable-version3 \
  --disable-avdevice --disable-avfilter --disable-postproc \
  --disable-bzlib --disable-zlib --disable-lzma --disable-iconv --disable-libopenjpeg \
  --disable-libopenh264 --disable-libvorbis --disable-libopus --disable-libx264 \
  --disable-libx265 --disable-libvpx --disable-libmp3lame --disable-libfdk-aac \
  --disable-libaom --disable-libwebp --disable-libsvtav1 --disable-libdav1d \
  --disable-vaapi --disable-vdpau --disable-vulkan --disable-cuda --disable-cuvid \
  --disable-libxcb --disable-libxcb-shm --disable-libxcb-shape --disable-libxcb-xfixes \
  --disable-alsa --disable-libpulse --disable-sdl2 --disable-gpl --disable-nonfree \
  --enable-mbedtls \
  --extra-cflags="-I$MBEDTLS_PREFIX/include -O3" \
  --extra-ldflags="-L$MBEDTLS_PREFIX/lib"
make -j8
make install
# What the player needs out of it: libavformat.so.60, libavcodec.so.60, libavutil.so.58,
# libswresample.so.4, libswscale.so.7. The player loads them with LD_PRELOAD (see the
# player package's app.conf), so the firmware libraries stay untouched.
echo "installed into $PREFIX"
