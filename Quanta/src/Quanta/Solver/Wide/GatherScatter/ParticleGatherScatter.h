#pragma once

#include <Quanta/Simd/Vector3Wide.h>
#include <Quanta/Softbodies/Softbody.h>

#include <cstddef>

namespace Quanta
{
	// Empty lanes point at this dummy particle.
	inline Particle* DummyParticle()
	{
		struct alignas(64) Padded
		{
			Particle particle;
		};

		static Padded padding = { { Math::Vector3::Zero(), 0.0f } };
		return &padding.particle;
	}

	template <typename F>
	struct ParticleWide
	{
		Simd::Vector3Wide<F> position;
		F invMass;
	};

	template <typename F>
	inline ParticleWide<F> GatherParticles(Particle* const* lanes)
	{
		const float* rows[Simd::kLanes<F>];
		for (int i = 0; i < Simd::kLanes<F>; i++)
			rows[i] = &lanes[i]->pos.x;

		ParticleWide<F> p;
		Simd::LoadColumns(rows, p.position.x, p.position.y, p.position.z, p.invMass);
		return p;
	}

	template <typename F>
	inline void ScatterParticles(Particle* const* lanes, const ParticleWide<F>& p, const int count)
	{
		float* rows[Simd::kLanes<F>];
		for (int i = 0; i < Simd::kLanes<F>; i++)
			rows[i] = &lanes[i]->pos.x;

		Simd::StoreColumns(p.position.x, p.position.y, p.position.z, p.invMass, rows, count);
	}
}