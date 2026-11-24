#pragma once

// Picks the SIMD backend from the compiler's own macros. The build sets the instruction set
// (/arch:AVX2, /arch:AVX512, -mavx512f, ...), and the compiler then defines __AVX2__ / __AVX512F__.
// Only the scalar backend has to be forced (QT_SIMD_FORCE_SCALAR, from QUANTA_SIMD=scalar).

#if defined(QT_SIMD_FORCE_SCALAR)
#define QT_SIMD_SCALAR 1

#elif defined(__aarch64__) || defined(_M_ARM64)
	// AArch64 always has NEON (with FMA, sqrt and division).
#define QT_SIMD_NEON 1
#include <arm_neon.h>

#elif defined(__x86_64__) || defined(_M_X64)
	// x64 always has SSE2; the Float4 backend assumes SSE4.1 (blendv, insert/extract, round) on top.
#define QT_SIMD_SSE4 1
#include <immintrin.h>

#if defined(__AVX512F__)
#define QT_SIMD_AVX512 1
#define QT_SIMD_AVX2 1
#elif defined(__AVX2__)
#define QT_SIMD_AVX2 1
#endif

#else
	// Unknown architecture: fall back to scalar.
#define QT_SIMD_SCALAR 1
#endif

// Fused multiply-add: one rounding instead of two, so results differ slightly from builds without it.
// Define QT_SIMD_NO_FMA to get the same numbers on every x64 instruction set (e.g. for replays across machines).
#if defined(__AVX2__) && !defined(QT_SIMD_NO_FMA) && !defined(QT_SIMD_FORCE_SCALAR)
#define QT_SIMD_FMA 1
#endif

namespace Quanta::Simd
{
	// Lanes of FloatW: the widest register of the backend.
#if defined(QT_SIMD_AVX512)
	constexpr int kWidth = 16;
#elif defined(QT_SIMD_AVX2)
	constexpr int kWidth = 8;
#else
	constexpr int kWidth = 4;   // SSE4, NEON, scalar
#endif
}