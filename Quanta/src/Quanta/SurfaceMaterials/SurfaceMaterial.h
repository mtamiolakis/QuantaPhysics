#pragma once

#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>

#include <algorithm>
#include <cmath>

namespace Quanta
{
	struct SurfaceMaterial
	{
	private:
		static float CombineValues(float a, float b, CombineMode mode)
		{
			switch (mode)
			{
			case CombineMode::Average:       return 0.5f * (a + b);
			case CombineMode::GeometricMean: return std::sqrt(a * b);
			case CombineMode::Minimum:       return std::min(a, b);
			case CombineMode::Multiply:      return a * b;
			case CombineMode::Maximum:       return std::max(a, b);
			default:                         return 0.5f * (a + b);
			}
		}

	public:
		// Friction
		float staticFriction;
		float kineticFriction;
		
		// Bounciness
		float restitution;

		// Rolling resistance for round objects
		float rollingResistance;

		CombineMode frictionCombine = CombineMode::GeometricMean;
		CombineMode restitutionCombine = CombineMode::Maximum;
		CombineMode rollingCombine = CombineMode::Maximum;

		static SurfaceMaterial FromDescription(const SurfaceMaterialDescription& desc)
		{
			return { desc.staticFriction, desc.kineticFriction, desc.restitution, desc.rollingResistance,
					 desc.frictionCombine, desc.restitutionCombine, desc.rollingCombine };
		}

		SurfaceMaterialDescription ExtractDescription() const
		{
			SurfaceMaterialDescription desc(staticFriction, kineticFriction, restitution, rollingResistance);
			desc.frictionCombine = frictionCombine;
			desc.restitutionCombine = restitutionCombine;
			desc.rollingCombine = rollingCombine;
			return desc;
		}

		static SurfaceMaterial Combine(const SurfaceMaterial& a, const SurfaceMaterial& b)
		{
			const CombineMode friction = std::max(a.frictionCombine, b.frictionCombine);
			const CombineMode restitution = std::max(a.restitutionCombine, b.restitutionCombine);
			const CombineMode rolling = std::max(a.rollingCombine, b.rollingCombine);

			SurfaceMaterial result = {};
			result.staticFriction = CombineValues(a.staticFriction, b.staticFriction, friction);
			result.kineticFriction = CombineValues(a.kineticFriction, b.kineticFriction, friction);
			result.restitution = CombineValues(a.restitution, b.restitution, restitution);
			result.rollingResistance = CombineValues(a.rollingResistance, b.rollingResistance, rolling);
			result.frictionCombine = friction;
			result.restitutionCombine = restitution;
			result.rollingCombine = rolling;
			return result;
		}
	};
}