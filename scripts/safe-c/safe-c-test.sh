#!/bin/bash
# Build and exercise the Safe C libjpeg-turbo core and TurboJPEG layer.
# Plain format readers/writers and command-line tools remain stock C objects;
# the library objects under test are Safe C objects.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/../.." && pwd)
cd "$ROOT"

if [[ -n ${SAFECXX:-} ]]; then SAFECC=$SAFECXX
elif [[ -n ${SAFEC:-} ]]; then SAFECC=$SAFEC
elif command -v safecc >/dev/null 2>&1; then SAFECC=$(command -v safecc)
elif [[ -n ${SAFE_C_LOCAL:-} && -x $SAFE_C_LOCAL/safecc ]]; then SAFECC=$SAFE_C_LOCAL/safecc
else SAFECC=$(ls -d "$HOME"/Tools/safe-c-*/bin/safecc 2>/dev/null | sort -V | tail -1 || true)
fi
if [[ -z ${SAFECC:-} || ! -x $SAFECC ]]; then
  echo "safecc not found; set SAFECXX or SAFE_C_LOCAL" >&2
  exit 2
fi
if ! "$SAFECC" --version 2>&1 | grep -q 'Safe C 0\.5\.28'; then
  echo "safe-c-test: Safe C 0.5.28 is required" >&2
  exit 2
fi
if [[ -z ${SDKROOT:-} ]] && command -v xcrun >/dev/null 2>&1; then
  export SDKROOT=$(xcrun --show-sdk-path)
fi

PLAIN_BUILD=${PLAIN_BUILD_DIR:-$ROOT/build-safec-test-plain}
SAFE_BUILD=${SAFE_BUILD_DIR:-$ROOT/build-safec-test}
case $(uname -m) in
  arm64|aarch64) SAFE_C_WITH_SIMD=${SAFE_C_WITH_SIMD:-ON} ;;
  *) SAFE_C_WITH_SIMD=${SAFE_C_WITH_SIMD:-OFF} ;;
esac
case $PLAIN_BUILD in /*) ;; *) PLAIN_BUILD=$ROOT/$PLAIN_BUILD;; esac
case $SAFE_BUILD in /*) ;; *) SAFE_BUILD=$ROOT/$SAFE_BUILD;; esac
WORK=${TMPDIR:-/tmp}/libjpeg-safec-test-$$
mkdir -p "$WORK/bin"
trap 'rm -rf "$WORK"' EXIT

cmake -S . -B "$PLAIN_BUILD" -G Ninja \
  -DWITH_SIMD=OFF -DWITH_TESTS=ON -DWITH_TOOLS=ON -DWITH_TURBOJPEG=ON \
  -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build "$PLAIN_BUILD" -j2 >/dev/null

bits=$(getconf LONG_BIT 2>/dev/null || echo 64)
# The precision wrappers use jsamplecomp.h token substitution, so their
# Safe C link signatures are intentionally different.  Disable only that
# cross-TU signature check for the runtime build; safe-c-check.sh still runs
# the front-end gate without it.
CC=$SAFECC CFLAGS='-fsafe-c -fsafe-c-bounds=runtime -fno-safe-c-link-check -mllvm -safe-c-ownership=false -Wno-unused-unsafe' \
cmake -S . -B "$SAFE_BUILD" -G Ninja \
  -DWITH_SIMD="$SAFE_C_WITH_SIMD" -DWITH_TESTS=ON -DWITH_TOOLS=ON -DWITH_TURBOJPEG=ON \
  -DCMAKE_BUILD_TYPE=Debug -DCMAKE_C_COMPILER_WORKS=1 \
  -DCMAKE_C_COMPILER_FORCED=TRUE -DCMAKE_SIZEOF_VOID_P=$((bits / 8)) \
  -DHAVE_FMEMOPEN=ON -DFLOATTEST8=fp-contract -DFLOATTEST12=fp-contract \
  >/dev/null
cmake --build "$SAFE_BUILD" -j2 --target jpeg-static >/dev/null

# Build only the Safe C library objects.  The BMP/PNG/PPM format support is
# deliberately linked from the plain build, just as in the reference ports.
safe_objects=$(ninja -C "$SAFE_BUILD" -t targets all |
  sed -n 's/^\(CMakeFiles\/turbojpeg-static.dir\/.*\.o\):.*/\1/p' |
  grep -v -E 'rdbmp|wrbmp|rdpng|wrpng|rdppm|wrppm' || true)
if [ -n "$safe_objects" ]; then
  # Object paths contain no whitespace in this project's build tree.
  ninja -C "$SAFE_BUILD" $safe_objects >/dev/null
fi

mkdir -p "$WORK/tj-objects"
cp -R "$PLAIN_BUILD/CMakeFiles/turbojpeg-static.dir/." "$WORK/tj-objects/"
cp -R "$SAFE_BUILD/CMakeFiles/turbojpeg-static.dir/." "$WORK/tj-objects/"
# The TurboJPEG archive is assembled manually because format readers remain
# stock objects.  Include the Safe C SIMD dispatcher and NEON objects too;
# otherwise its core objects have unresolved jsimd_* references at link time.
if [ -d "$SAFE_BUILD/simd/CMakeFiles/simd.dir" ]; then
  mkdir -p "$WORK/tj-objects/simd"
  cp -R "$SAFE_BUILD/simd/CMakeFiles/simd.dir/." "$WORK/tj-objects/simd/"
fi
find "$PLAIN_BUILD/src/spng/CMakeFiles" -name '*.o' -print0 |
  xargs -0 ar rcs "$WORK/libturbojpeg.a"
find "$WORK/tj-objects" -name '*.o' -print0 | xargs -0 ar rcs "$WORK/libturbojpeg.a"

link_safe() {
  local target=$1 output=$2 cmd
  cmd=$(ninja -C "$PLAIN_BUILD" -t commands "$target" | tail -1)
  cmd=${cmd//libjpeg.a/$SAFE_BUILD\/libjpeg.a}
  cmd=${cmd//libturbojpeg.a/$WORK\/libturbojpeg.a}
  cmd=${cmd/-o $target/-o $output}
  (cd "$PLAIN_BUILD" && eval "$cmd")
}
for target in cjpeg-static djpeg-static jpegtran-static example-static tjunittest-static; do
  link_safe "$target" "$WORK/bin/${target%-static}-safe"
done

# Byte-identical compression and decompression smoke tests.  The plain build
# is scalar; on ARM64 the Safe C build exercises NEON.  Repeat the Safe C
# smoke tests with JSIMD_FORCENONE to compare the same kernels against scalar.
"$PLAIN_BUILD/cjpeg-static" -sample 2x2 -quality 100 -dct fast \
  -scans testimages/test.scan -outfile "$WORK/plain.jpg" testimages/testorig.ppm
"$WORK/bin/cjpeg-safe" -sample 2x2 -quality 100 -dct fast \
  -scans testimages/test.scan -outfile "$WORK/safe.jpg" testimages/testorig.ppm
cmp "$WORK/plain.jpg" "$WORK/safe.jpg"
"$PLAIN_BUILD/djpeg-static" -dct float -ppm -outfile "$WORK/plain.ppm" "$WORK/plain.jpg"
"$WORK/bin/djpeg-safe" -dct float -ppm -outfile "$WORK/safe.ppm" "$WORK/safe.jpg"
cmp "$WORK/plain.ppm" "$WORK/safe.ppm"

if [ "$SAFE_C_WITH_SIMD" = "ON" ]; then
  JSIMD_FORCENONE=1 "$WORK/bin/cjpeg-safe" -sample 2x2 -quality 100 -dct fast \
    -scans testimages/test.scan -outfile "$WORK/safe-scalar.jpg" testimages/testorig.ppm
  cmp "$WORK/plain.jpg" "$WORK/safe-scalar.jpg"
  JSIMD_FORCENONE=1 "$WORK/bin/djpeg-safe" -dct float -ppm \
    -outfile "$WORK/safe-scalar.ppm" "$WORK/safe-scalar.jpg"
  cmp "$WORK/plain.ppm" "$WORK/safe-scalar.ppm"

  # Exercise the NEON color, sampling, DCT, quantization, Huffman, and IDCT
  # paths against the same Safe C build with its dispatcher forced to scalar.
  for dct in fast int float; do
    for sample in 1x1 2x2; do
      "$WORK/bin/cjpeg-safe" -dct "$dct" -sample "$sample" -quality 90 \
        -outfile "$WORK/neon-$dct-$sample.jpg" testimages/testorig.ppm
      JSIMD_FORCENONE=1 "$WORK/bin/cjpeg-safe" -dct "$dct" -sample "$sample" \
        -quality 90 -outfile "$WORK/scalar-$dct-$sample.jpg" \
        testimages/testorig.ppm
      cmp "$WORK/neon-$dct-$sample.jpg" "$WORK/scalar-$dct-$sample.jpg"
      for idct in fast int float; do
        "$WORK/bin/djpeg-safe" -dct "$idct" -ppm \
          -outfile "$WORK/neon-$dct-$sample-$idct.ppm" \
          "$WORK/neon-$dct-$sample.jpg"
        JSIMD_FORCENONE=1 "$WORK/bin/djpeg-safe" -dct "$idct" -ppm \
          -outfile "$WORK/scalar-$dct-$sample-$idct.ppm" \
          "$WORK/neon-$dct-$sample.jpg"
        cmp "$WORK/neon-$dct-$sample-$idct.ppm" \
          "$WORK/scalar-$dct-$sample-$idct.ppm"
      done
    done
  done
fi

# Run the TurboJPEG regression executable against the Safe C archive.  The
# full variant list is opt-in because Safe C runtime checks are intentionally
# slower than the stock build.
variants=(default)
if [[ ${SAFE_C_FULL_TESTS:-0} = 1 ]]; then
  variants=(default alloc yuv yuv-alloc yuv-nopad lossless lossless-alloc bmp
    precision12 precision12-alloc precision2-lossless precision16-lossless
    precision16-lossless-alloc precision16-bmp)
fi
for variant in "${variants[@]}"; do
  args=""
  case $variant in
    default) ;;
    alloc) args="-alloc";;
    yuv) args="-yuv";;
    yuv-alloc) args="-yuv -alloc";;
    yuv-nopad) args="-yuv -noyuvpad";;
    lossless) args="-lossless";;
    lossless-alloc) args="-lossless -alloc";;
    bmp) args="-bmp";;
    precision12) args="-precision 12";;
    precision12-alloc) args="-precision 12 -alloc";;
    precision2-lossless) args="-precision 2 -lossless";;
    precision16-lossless) args="-precision 16 -lossless";;
    precision16-lossless-alloc) args="-precision 16 -lossless -alloc";;
    precision16-bmp) args="-precision 16 -bmp";;
  esac
  echo "Safe C TurboJPEG: $variant"
  (cd "$WORK" && "$WORK/bin/tjunittest-safe" $args) >"$WORK/$variant.log" 2>&1 || {
    tail -40 "$WORK/$variant.log" >&2
    exit 1
  }
done

if [[ ${SAFE_C_PLAIN_TESTS:-0} = 1 ]]; then
  ctest --test-dir "$PLAIN_BUILD" --output-on-failure
fi

echo "Safe C build and runtime tests passed"
