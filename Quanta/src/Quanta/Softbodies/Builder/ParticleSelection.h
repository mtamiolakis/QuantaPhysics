#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Collections/Span.h>

#include <vector>

namespace Quanta::ParticleSelection
{
	// Each appends the matching particles to 'out' and returns how many it added. Positions are the description's (body space).

	// Particles inside the box of half extents 'halfExtents' at 'pose'.
	QUANTA_API int InBox(const SoftbodyDescription& desc, const Math::Pose& pose, const Math::Vector3& halfExtents, std::vector<uint32_t>& out);

	// Particles within 'radius' of 'center'.
	QUANTA_API int InSphere(const SoftbodyDescription& desc, const Math::Vector3& center, float radius, std::vector<uint32_t>& out);

	// Particles furthest along 'direction', down to 'tolerance' (m) below the furthest: e.g. the top edge of a cloth.
	QUANTA_API int Furthest(const SoftbodyDescription& desc, const Math::Vector3& direction, float tolerance, std::vector<uint32_t>& out);

	// The particles of a group.
	QUANTA_API int InGroup(const SoftbodyDescription& desc, int groupIndex, std::vector<uint32_t>& out);
}