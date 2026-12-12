#pragma once

#include <cstdint>
#include <vector>

namespace Quanta
{
	/**
	 * @brief How a builder spreads the body's mass over its particles.
	 * @ingroup Softbodies
	 */
	enum class MassDistribution : uint8_t
	{
		ParticleBased,   ///< Every particle gets the same mass.
		Uniform          ///< By the length, area or volume of the elements around each particle, like a uniform density.
	};

	/**
	 * @brief What a builder outputs besides the description, for making shapes and mapping render meshes.
	 * @ingroup Softbodies
	 */
	struct SoftbodyBuildOutput
	{
		static constexpr uint32_t kNoParticle = 0xFFFFFFFFu;	///< Marks an input vertex that has no particle.

		std::vector<uint32_t> particleOfVertex;   ///< Each input vertex's particle, or #kNoParticle for a vertex no element uses.
		std::vector<uint32_t> shapeIndices;       ///< The segments (2 particle indices each) or triangles (3 each), ready for the segments or triangles shape description.
		std::vector<uint32_t> surfaceParticles;   ///< The particles the surface triangles use, ready for the particles shape description. Only filled by VolumetricSoftbodyBuilder for now.
	};
}