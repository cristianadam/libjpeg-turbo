# Safe C port

This tree contains a Safe C port of libjpeg-turbo's library code.  The port is
verified with Safe C **0.5.28** (`safecc`) on macOS/arm64.  Set `SDKROOT` to the
Xcode SDK before compiling on macOS.  Safe C 0.5.28 requires
`-fsafe-c-bounds=runtime` for this runtime-checked port; the Safe C scripts and
CI enforce both the compiler version and that flag.

## Scope

The Safe C objects cover the canonical libjpeg compressor/decompressor,
precision-specific wrapper translation units, arithmetic coding, memory
management, DCT/IDCT, color conversion, quantization, transcoding, and the
TurboJPEG API layer (`turbojpeg.c`, `turbojpeg-mp.c`, `transupp.c`, and the
TurboJPEG source/destination managers).  Command-line tools, test programs,
and the BMP/PNG/PPM format readers and writers remain ordinary C objects, as
in the reference Safe C ports.

On ARM64, `WITH_SIMD=ON` now builds the ARM64 NEON color conversion, sampling,
DCT/IDCT, quantization, and Huffman kernels as well as the SIMD dispatcher.
The scalar core remains available through `JSIMD_FORCENONE=1`.  Safe C builds
on other architectures retain the portable C paths; x86 NASM assembly is not
part of this port.

## Annotation model

`src/jsafe-c.h` provides project macros which expand to nothing for stock
compilers.  Public structure layouts and public APIs are unchanged: no fat
`__bidi_indexable` member was added to a public, copyable structure.  Caller
buffers are followed through bounded local views, internal allocations use
explicit sizes, and opaque casts are confined to small documented `__unsafe`
helpers.  Nullable API fields are annotated where the existing API permits
NULL.

`J_FORGE_BIDI(T, p, n)` takes an **element count** and derives the byte size
from `T`; `J_FORGE_BYTES(T, p, n)` takes an explicit **byte count**.  This
distinction is required by Safe C 0.5.28 and prevents both short views and
accidentally enlarged views.

The virtual-array control structures are shared through `jmemsys.h`, so all
Safe C translation units see the same internal type definitions.  The
precision wrappers intentionally have different Safe C type environments
(they use `jsamplecomp.h` token substitution); object builds therefore use
`-fno-safe-c-link-check`.  This suppresses only Safe C's cross-translation-unit
link signature check.  The front-end memory safety gate is still run without
that flag and must remain at zero errors and zero warnings.

### NEON trust boundaries

The ARM64 NEON implementation uses function-level `J_SIMD_UNSAFE` (Safe C
`__unsafe`) only on the audited vector kernels and their small internal helper
functions.  It is not a blanket suppression for the core.  Each kernel keeps
the public SIMD ABI declarations plain and creates explicitly annotated local
cursor types in `simd/jsimdint.h`; row, plane, coefficient-block, quantizer,
and output extents are supplied by the existing libjpeg core contracts.  The
vector load/store builtins are the explicit trust boundary at those function
boundaries.  Temporary tail buffers and the existing padded-input contracts
are documented at the affected kernels.

The SIMD dispatcher uses small `__unsafe` helpers for the compressor and
decompressor common-prefix casts.  The downsampler adapters in `jcsample.c`
keep the private bounded-view function-pointer type unchanged while confining
the plain SIMD ABI conversion to a documented helper.  No public structure
layout was changed to accommodate these annotations.

CMake's generic NEON intrinsic probes are ordinary C and cannot themselves be
compiled as unchecked Safe C builtins.  For an ARM64 `safecc` build,
`simd/CMakeLists.txt` records the known 0.5.28 capabilities directly; the
front-end and object gates still compile every actual kernel.  Stock compiler
probe behavior is unchanged.

## Verification

- `scripts/safe-c/safe-c-check.sh`: **122 translation units** (106 core/TurboJPEG
  units plus 16 ARM64 SIMD/dispatcher units), **0 front-end errors and 0
  warnings**.  `SAFE_C_OBJECTS=1` also compiles every object successfully.
- Safe C runtime tests passed for the default, allocation, YUV, lossless, BMP,
  12-bit, and 16-bit TurboJPEG variants (14 variant runs).
- On ARM64, compression and decompression smoke outputs are byte-identical to
  the plain build.  A NEON versus `JSIMD_FORCENONE=1` matrix also passed:
  six compression comparisons (fast/int/float DCT by 1x1/2x2 sampling) and 18
  decompression comparisons (fast/int/float IDCT for each case).
- Plain scalar CTest: **664/664 tests passed**.  A separate stock ARM64
  `WITH_SIMD=ON` build also passed **664/664 tests**.
- The ownership-enabled tier is informational, not a gate.  It reports
  residual borrow, pointer-to-pointer, function-pointer, and ownership-cast
  diagnostics across the precision-specific translation units.  These are
  documented rather than hidden with blanket `__unsafe` blocks.

Run the gates with:

```sh
export SDKROOT=$(xcrun --show-sdk-path)  # macOS
SAFECXX=/path/to/safecc SAFEC_REQUIRED=1 SAFE_C_OBJECTS=1 \
  scripts/safe-c/safe-c-check.sh
SAFECXX=/path/to/safecc scripts/safe-c/safe-c-test.sh
```

ARM64 enables SIMD by default in these scripts.  Set `SAFE_C_WITH_SIMD=OFF` to
request the scalar Safe C configuration explicitly.  Set
`SAFE_C_FULL_TESTS=1` to run every TurboJPEG variant and
`SAFE_C_PLAIN_TESTS=1` to run the complete stock CTest suite as well.  The
scripts locate `safecc` through `SAFECXX`, `SAFEC`, `PATH`, `SAFE_C_LOCAL`, or
the documented `~/Tools/safe-c-*` convention, and reject versions other than
0.5.28.  `.github/workflows/safe-c.yml` runs the gates in CI on macOS/arm64.

## SIMD status and limitations

ARM64 NEON is enabled in Safe C builds and is exercised by the runtime gates.
The x86 assembly paths remain outside the Safe C core, and ARM32/other
architecture SIMD paths are not enabled under Safe C.  The ordinary C format
readers/writers and command-line tools are still stock objects.  Safe C runtime
checks can add overhead; no claim is made that the NEON build has the same
performance as a stock build.

## Benchmark

Measured on macOS/arm64 with Safe C 0.5.28, using Release (`-O3 -DNDEBUG`)
stock and Safe C builds, both with `WITH_SIMD=ON` (ARM64 NEON).  The benchmark
used a 227x149 BGR image at quality 75 and:

```sh
tjbench-static testimages/testorig.ppm 75 -benchtime 3 -warmup 0.5 -nowrite -quiet
```

Values are Mpixels/sec; parentheses show the Safe C slowdown.  The table gives
the average of two runs.  The Safe C library objects were used with the same
stock format readers in both builds.

| JPEG format | Compress: stock → Safe C | Decompress: stock → Safe C |
|---|---:|---:|
| Grayscale | 769.3 → 694.7 (**1.11×**) | 834.2 → 307.6 (**2.71×**) |
| 4:2:0 | 544.9 → 471.4 (**1.16×**) | 560.2 → 489.7 (**1.14×**) |
| 4:2:2 | 448.2 → 384.9 (**1.16×**) | 496.7 → 428.1 (**1.16×**) |
| 4:4:4 | 323.3 → 276.1 (**1.17×**) | 418.9 → 354.2 (**1.18×**) |

These are current SIMD-enabled measurements; no separate scalar Safe C
benchmark was run.

## Runtime review notes

The runtime pass fixed issues that a syntax-only gate cannot detect: direct
`setjmp`/`longjmp` error handling, range-table base handling in the IDCTs,
rounded-up upsampler row extents, zero-component output-dimension paths, and
nullable entropy/transform state.  The SIMD dispatcher also checks nullable
color-converter state before indirect calls.  The benchmark results above are
from the SIMD-enabled Release builds.
