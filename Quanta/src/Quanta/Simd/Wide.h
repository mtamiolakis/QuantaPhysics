#pragma once

#include <Quanta/Simd/Float4.h>
#include <Quanta/Simd/Float8.h>
#include <Quanta/Simd/Float16.h>

// Code written for any register type F uses the operations shared by every width (Add, Mul, MulAdd,
// Less, Select, LoadColumns, StoreUnaligned, ...) and gets the rest from WideOps<F>.
namespace Quanta::Simd
{
	// What generic code needs to know about a register type: its lane count, its mask type,
	// and the functions that return an F without taking one (so they can't be found by overloading).
	template <typename F>
	struct WideOps;

	template <>
	struct WideOps<Float4>
	{
		using Mask = Mask4;
		static constexpr int kLanes = 4;

		static Float4 Zero() { return Simd::Zero(); }
		static Float4 Splat(const float value) { return Simd::Splat(value); }
		static Float4 Load(const float* data) { return Simd::LoadUnaligned(data); }
	};

#if defined(__AVX2__)
	template <>
	struct WideOps<Float8>
	{
		using Mask = Mask8;
		static constexpr int kLanes = 8;

		static Float8 Zero() { return Zero8(); }
		static Float8 Splat(const float value) { return Splat8(value); }
		static Float8 Load(const float* data) { return LoadUnaligned8(data); }
	};
#endif

#if defined(__AVX512F__)
	template <>
	struct WideOps<Float16>
	{
		using Mask = Mask16;
		static constexpr int kLanes = 16;

		static Float16 Zero() { return Zero16(); }
		static Float16 Splat(const float value) { return Splat16(value); }
		static Float16 Load(const float* data) { return LoadUnaligned16(data); }
	};
#endif

	// Lanes of a register type: kLanes<Float8> == 8.
	template <typename F>
	constexpr int kLanes = WideOps<F>::kLanes;

	// This build's widest register type, and its mask.
#if defined(QT_SIMD_AVX512)
	using FloatW = Float16;
#elif defined(QT_SIMD_AVX2)
	using FloatW = Float8;
#else
	using FloatW = Float4;
#endif
	using MaskW = WideOps<FloatW>::Mask;

	static_assert(kLanes<FloatW> == kWidth, "kWidth must match FloatW");
}