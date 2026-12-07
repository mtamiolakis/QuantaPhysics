#pragma once

#include <Quanta/Simd/QuaternionWide.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <cstddef>

namespace Quanta
{
	// The rows are read as blocks of 4 floats.
	static_assert(offsetof(RigidbodyState, invMass) == 12 && offsetof(RigidbodyState, rotation) == 16 && offsetof(RigidbodyState, invInertia) == 32 && offsetof(RigidbodyState, motionLocks) == 44,
		"The rigidbody gather expects position + invMass, rotation, and invInertia + locks in consecutive blocks of 4 floats");

	// Static sides and empty lanes point at this body: it never moves.
	inline RigidbodyState* DummyRigidbody()
	{
		static RigidbodyState dummy = { Math::Vector3::Zero(), 0.0f, Math::Quaternion::Identity(), Math::Vector3::Zero(), 0u, 0.0f, 0.0f, 0.0f };
		return &dummy;
	}

	template <typename F>
	struct RigidbodyWide
	{
		Simd::Vector3Wide<F> position;
		F invMass;
		Simd::QuaternionWide<F> rotation;
		Simd::Vector3Wide<F> invInertia;   // In the mass frame

		// MotionLocks 
		// 1 on the free axes, 0 on the locked ones
		bool locked;
		Simd::Vector3Wide<F> freeLinear;
		Simd::Vector3Wide<F> freeAngular;
	};

	// Multiplies per axis
	template <typename F>
	inline Simd::Vector3Wide<F> PerAxis(const Simd::Vector3Wide<F>& a, const Simd::Vector3Wide<F>& b)
	{
		return { a.x * b.x, a.y * b.y, a.z * b.z };
	}

	// The lanes' motion locks as 1 (free) or 0 (locked) per axis.
	template <typename F>
	inline void GatherFreeAxes(RigidbodyState* const* lanes, RigidbodyWide<F>& b)
	{
		using Ops = Simd::WideOps<F>;
		constexpr int N = Simd::kLanes<F>;

		float free[6][N];
		for (int i = 0; i < N; i++)
		{
			const uint32_t locks = lanes[i]->motionLocks;
			for (int axis = 0; axis < 6; axis++)
				free[axis][i] = ((locks >> axis) & 1u) != 0 ? 0.0f : 1.0f;
		}

		b.freeLinear = { Ops::Load(free[0]), Ops::Load(free[1]), Ops::Load(free[2]) };
		b.freeAngular = { Ops::Load(free[3]), Ops::Load(free[4]), Ops::Load(free[5]) };
	}

	template <typename F>
	inline Simd::Vector3Wide<F> GatherFreeLinearAxes(RigidbodyState* const* lanes)
	{
		using Ops = Simd::WideOps<F>;
		constexpr int N = Simd::kLanes<F>;

		float free[3][N];
		for (int i = 0; i < N; i++)
		{
			const uint32_t locks = lanes[i]->motionLocks;
			for (int axis = 0; axis < 3; axis++)
				free[axis][i] = ((locks >> axis) & 1u) != 0 ? 0.0f : 1.0f;
		}

		return { Ops::Load(free[0]), Ops::Load(free[1]), Ops::Load(free[2]) };
	}

	template <typename F>
	inline RigidbodyWide<F> GatherRigidbodies(RigidbodyState* const* lanes)
	{
		constexpr int N = Simd::kLanes<F>;

		const float* positionRows[N];
		const float* rotationRows[N];
		const float* inertiaRows[N];
		uint32_t anyLocks = 0;
		for (int i = 0; i < N; i++)
		{
			positionRows[i] = &lanes[i]->position.x;
			rotationRows[i] = &lanes[i]->rotation.x;
			inertiaRows[i] = &lanes[i]->invInertia.x;
			anyLocks |= lanes[i]->motionLocks;
		}

		RigidbodyWide<F> b;
		F unused;
		Simd::LoadColumns(positionRows, b.position.x, b.position.y, b.position.z, b.invMass);
		Simd::LoadColumns(rotationRows, b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w);
		Simd::LoadColumns(inertiaRows, b.invInertia.x, b.invInertia.y, b.invInertia.z, unused);

		b.locked = anyLocks != 0;
		if (b.locked)
			GatherFreeAxes(lanes, b);

		return b;
	}

	template <typename F>
	inline void ScatterRigidbodies(RigidbodyState* const* lanes, const RigidbodyWide<F>& b, const int count)
	{
		constexpr int N = Simd::kLanes<F>;

		const int moving = Simd::MoveMask(Simd::Greater(b.invMass, Simd::WideOps<F>::Zero()));

		float discard[4];
		float* positionRows[N];
		float* rotationRows[N];
		for (int i = 0; i < N; i++)
		{
			const bool write = ((moving >> i) & 1) != 0;
			positionRows[i] = write ? &lanes[i]->position.x : discard;
			rotationRows[i] = write ? &lanes[i]->rotation.x : discard;
		}

		Simd::StoreColumns(b.position.x, b.position.y, b.position.z, b.invMass, positionRows, count);
		Simd::StoreColumns(b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w, rotationRows, count);
	}

	// Applies each body's world-space inverse inertia to a world-space vector.
	// Respects locked axis.
	template <typename F>
	inline Simd::Vector3Wide<F> ApplyInverseInertia(const RigidbodyWide<F>& b, const Simd::Vector3Wide<F>& v)
	{
		const Simd::Vector3Wide<F> in = b.locked ? PerAxis(v, b.freeAngular) : v;
		const Simd::Vector3Wide<F> local = Simd::Rotate(Simd::Conjugate(b.rotation), in);
		const Simd::Vector3Wide<F> world = Simd::Rotate(b.rotation, Simd::Vector3Wide<F>{ local.x* b.invInertia.x, local.y* b.invInertia.y, local.z* b.invInertia.z });
		return b.locked ? PerAxis(world, b.freeAngular) : world;
	}

	// Turns each body by the small rotation vector: q += 1/2 [rotation, 0] q, renormalised. Lanes that can't move stay as they are.
	template <typename F>
	inline void TurnBy(RigidbodyWide<F>& b, const Simd::Vector3Wide<F>& rotation)
	{
		using Ops = Simd::WideOps<F>;

		const Simd::QuaternionWide<F> spin = { rotation.x, rotation.y, rotation.z, Ops::Zero() };
		const Simd::QuaternionWide<F> dq = spin * b.rotation;
		const F half = Ops::Splat(0.5f);

		const Simd::QuaternionWide<F> turned = Simd::Normalized(Simd::QuaternionWide<F>{
			Simd::MulAdd(half, dq.x, b.rotation.x),
				Simd::MulAdd(half, dq.y, b.rotation.y),
				Simd::MulAdd(half, dq.z, b.rotation.z),
				Simd::MulAdd(half, dq.w, b.rotation.w) });

		b.rotation = Simd::Select(Simd::Greater(b.invMass, Ops::Zero()), turned, b.rotation);
	}
}