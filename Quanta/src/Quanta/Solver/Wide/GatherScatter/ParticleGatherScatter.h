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

	// Empty lanes, and lanes added without previous positions, point at this.
	inline const Math::Vector3* DummyPreviousPosition()
	{
		static const Math::Vector3 position = Math::Vector3::Zero();
		return &position;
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

	// Gathers the lanes' previous positions. A Vector3 is 12 bytes, so they're read one by one instead of as 4-float rows.
	template <typename F>
	inline Simd::Vector3Wide<F> GatherPreviousPositions(const Math::Vector3* const* lanes)
	{
		constexpr int W = Simd::kLanes<F>;

		alignas(64) float x[W], y[W], z[W];
		for (int i = 0; i < W; i++)
		{
			x[i] = lanes[i]->x;
			y[i] = lanes[i]->y;
			z[i] = lanes[i]->z;
		}

		Simd::Vector3Wide<F> v;
		v.x = Simd::WideOps<F>::Load(x);
		v.y = Simd::WideOps<F>::Load(y);
		v.z = Simd::WideOps<F>::Load(z);
		return v;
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