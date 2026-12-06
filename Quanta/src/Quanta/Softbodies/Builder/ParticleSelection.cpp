#include "qtpch.h"
#include "ParticleSelection.h"

#include <Quanta/Diagnostics/Assert.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace Quanta::ParticleSelection
{
	int InBox(const SoftbodyDescription& desc, const Math::Pose& pose, const Math::Vector3& halfExtents, std::vector<uint32_t>& out)
	{
		const size_t before = out.size();

		for (size_t i = 0; i < desc.particles.size(); i++)
		{
			const Math::Vector3 local = pose.WorldToLocal(desc.particles[i].position);
			if (std::abs(local.x) <= halfExtents.x && std::abs(local.y) <= halfExtents.y && std::abs(local.z) <= halfExtents.z)
				out.push_back((uint32_t)i);
		}

		return (int)(out.size() - before);
	}

	int InSphere(const SoftbodyDescription& desc, const Math::Vector3& center, float radius, std::vector<uint32_t>& out)
	{
		const size_t before = out.size();
		const float radiusSqr = radius * radius;

		for (size_t i = 0; i < desc.particles.size(); i++)
		{
			if ((desc.particles[i].position - center).LengthSqr() <= radiusSqr)
				out.push_back((uint32_t)i);
		}

		return (int)(out.size() - before);
	}

	int Furthest(const SoftbodyDescription& desc, const Math::Vector3& direction, float tolerance, std::vector<uint32_t>& out)
	{
		const float lengthSqr = direction.LengthSqr();
		QT_ASSERT(lengthSqr > 0.0f, "Furthest needs a non-zero direction");

		const Math::Vector3 axis = direction * (1.0f / std::sqrt(lengthSqr));

		float furthest = -std::numeric_limits<float>::max();
		for (const ParticleDescription& particle : desc.particles)
			furthest = std::max(furthest, Math::Vector3::Dot(particle.position, axis));

		const size_t before = out.size();
		for (size_t i = 0; i < desc.particles.size(); i++)
		{
			if (Math::Vector3::Dot(desc.particles[i].position, axis) >= furthest - tolerance)
				out.push_back((uint32_t)i);
		}

		return (int)(out.size() - before);
	}

	int InGroup(const SoftbodyDescription& desc, int groupIndex, std::vector<uint32_t>& out)
	{
		QT_ASSERT(groupIndex >= 0 && (size_t)groupIndex < desc.particleGroups.size(), "Particle group index out of range");

		const std::vector<uint32_t>& particles = desc.particleGroups[groupIndex].particles;
		out.insert(out.end(), particles.begin(), particles.end());
		return (int)particles.size();
	}
}