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
	};

	template <typename F>
	inline RigidbodyWide<F> GatherRigidbodies(RigidbodyState* const* lanes)
	{
		constexpr int N = Simd::kLanes<F>;

		const float* positionRows[N];
		const float* rotationRows[N];
		const float* inertiaRows[N];
		for (int i = 0; i < N; i++)
		{
			positionRows[i] = &lanes[i]->position.x;
			rotationRows[i] = &lanes[i]->rotation.x;
			inertiaRows[i] = &lanes[i]->invInertia.x;
		}

		RigidbodyWide<F> b;
		F unused;
		Simd::LoadColumns(positionRows, b.position.x, b.position.y, b.position.z, b.invMass);
		Simd::LoadColumns(rotationRows, b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w);
		Simd::LoadColumns(inertiaRows, b.invInertia.x, b.invInertia.y, b.invInertia.z, unused);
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
	template <typename F>
	inline Simd::Vector3Wide<F> ApplyInverseInertia(const RigidbodyWide<F>& b, const Simd::Vector3Wide<F>& v)
	{
		const Simd::Vector3Wide<F> local = Simd::Rotate(Simd::Conjugate(b.rotation), v);
		return Simd::Rotate(b.rotation, Simd::Vector3Wide<F>{ local.x* b.invInertia.x, local.y* b.invInertia.y, local.z* b.invInertia.z });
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