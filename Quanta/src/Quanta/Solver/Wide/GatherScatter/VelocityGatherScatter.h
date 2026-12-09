#pragma once

#include <Quanta/Solver/Wide/GatherScatter/RigidbodyGatherScatter.h>
#include <Quanta/Rigidbodies/MotionLockBits.h>
#include <Quanta/Solver/Wide/SolverContext.h>
#include <Quanta/Simd/Vector3Wide.h>

namespace Quanta
{
	// The rows are read as blocks of 4 floats, overlapping so that no read passes the end of a struct.
	static_assert(sizeof(RigidbodyVelocity) == 24 && offsetof(RigidbodyVelocity, angularVel) == 12, "The velocity gather expects 6 consecutive floats");
	static_assert(sizeof(Math::Matrix3x3) == 36, "The inertia gather expects 9 consecutive floats");

	// Static sides and empty lanes read these: no motion, and nothing moves them.
	inline const RigidbodyVelocity* DummyVelocity()
	{
		static const RigidbodyVelocity dummy = { Math::Vector3::Zero(), Math::Vector3::Zero() };
		return &dummy;
	}

	inline const Math::Matrix3x3* DummyInverseInertia()
	{
		static const Math::Matrix3x3 dummy(Math::Vector3::Zero(), Math::Vector3::Zero(), Math::Vector3::Zero());
		return &dummy;
	}

	// What the velocity pass needs from W bodies.
	template <typename F>
	struct RigidbodyVelocityWide
	{
		Simd::Vector3Wide<F> linear;
		Simd::Vector3Wide<F> angular;
		Simd::Vector3Wide<F> prevLinear;
		Simd::Vector3Wide<F> prevAngular;
		Simd::Vector3Wide<F> invInertia[3];   // World space, by column. Locked axes already zeroed out
		F invMass;

		// Locks for the linear motion. 0 for locked, 1 for free
		bool locked;
		Simd::Vector3Wide<F> freeLinear;

		RigidbodyVelocity* lanes[Simd::kLanes<F>];   // nullptr for a static side and for padding
	};

	template <typename F>
	inline void LoadVelocities(const RigidbodyVelocity* const* lanes, Simd::Vector3Wide<F>& linear, Simd::Vector3Wide<F>& angular)
	{
		constexpr int N = Simd::kLanes<F>;

		const float* first[N];
		const float* second[N];
		for (int i = 0; i < N; i++)
		{
			first[i] = &lanes[i]->linearVel.x;    // lx ly lz ax
			second[i] = &lanes[i]->linearVel.z;   // lz ax ay az
		}

		F unused;
		Simd::LoadColumns(first, linear.x, linear.y, linear.z, unused);
		Simd::LoadColumns(second, unused, angular.x, angular.y, angular.z);
	}

	template <typename F>
	inline RigidbodyVelocityWide<F> GatherRigidbodyVelocities(RigidbodyState* const* lanes, const SolverContext& context)
	{
		constexpr int N = Simd::kLanes<F>;

		RigidbodySet& active = context.rigidbodies->GetActiveSet();
		const RigidbodyState* const firstState = active.currState.data();
		const RigidbodyState* const dummy = DummyRigidbody();

		RigidbodyVelocityWide<F> b;
		const RigidbodyVelocity* velocity[N];
		const RigidbodyVelocity* previous[N];
		const float* massRows[N];
		const float* inertiaA[N];
		const float* inertiaB[N];
		const float* inertiaC[N];

		uint32_t anyLocks = 0;
		for (int i = 0; i < N; i++)
		{
			const bool isBody = lanes[i] != dummy;
			const size_t index = isBody ? (size_t)(lanes[i] - firstState) : 0;

			b.lanes[i] = isBody ? &active.vel[index] : nullptr;
			velocity[i] = isBody ? &active.vel[index] : DummyVelocity();
			previous[i] = isBody ? &active.prevVel[index] : DummyVelocity();
			massRows[i] = &lanes[i]->position.x;
			anyLocks |= lanes[i]->motionLocks;

			const float* const m = &(isBody ? &active.invInertiaWorld[index] : DummyInverseInertia())->col[0].x;
			inertiaA[i] = m;       // c0x c0y c0z c1x
			inertiaB[i] = m + 4;   // c1y c1z c2x c2y
			inertiaC[i] = m + 5;   // c1z c2x c2y c2z
		}

		LoadVelocities<F>(velocity, b.linear, b.angular);
		LoadVelocities<F>(previous, b.prevLinear, b.prevAngular);

		F unusedX, unusedY, unusedZ;
		Simd::LoadColumns(massRows, unusedX, unusedY, unusedZ, b.invMass);
		Simd::LoadColumns(inertiaA, b.invInertia[0].x, b.invInertia[0].y, b.invInertia[0].z, b.invInertia[1].x);
		Simd::LoadColumns(inertiaB, b.invInertia[1].y, b.invInertia[1].z, b.invInertia[2].x, b.invInertia[2].y);
		Simd::LoadColumns(inertiaC, unusedX, unusedY, unusedZ, b.invInertia[2].z);

		b.locked = (anyLocks & MotionLockBits::kLinear) != 0;
		if (b.locked)
			b.freeLinear = GatherFreeLinearAxes<F>(lanes);

		return b;
	}

	// Writes back the bodies that can move.
	template <typename F>
	inline void ScatterRigidbodyVelocities(const RigidbodyVelocityWide<F>& b, const int count)
	{
		constexpr int N = Simd::kLanes<F>;

		const int moving = Simd::MoveMask(Simd::Greater(b.invMass, Simd::WideOps<F>::Zero()));

		float discard[4];
		float* first[N];
		float* second[N];
		for (int i = 0; i < N; i++)
		{
			const bool write = b.lanes[i] != nullptr && ((moving >> i) & 1) != 0;
			first[i] = write ? &b.lanes[i]->linearVel.x : discard;
			second[i] = write ? &b.lanes[i]->linearVel.z : discard;
		}

		Simd::StoreColumns(b.linear.x, b.linear.y, b.linear.z, b.angular.x, first, count);
		Simd::StoreColumns(b.linear.z, b.angular.x, b.angular.y, b.angular.z, second, count);
	}
}