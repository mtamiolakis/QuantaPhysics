#pragma once

#include <cstdint>
#include <vector>

namespace Quanta
{
	// How a builder spreads the body's mass over its particles.
	enum class MassDistribution : uint8_t
	{
		ParticleBased,   // Each particle gets mass / particle count
		Uniform          // By the elements' length, area or volume
	};

	// What a builder returns besides the description.
	struct SoftbodyBuildOutput
	{
		static constexpr uint32_t kNoParticle = 0xFFFFFFFFu;

		std::vector<uint32_t> particleOfVertex;   // Input vertex -> its particle, kNoParticle for vertices no element uses
		std::vector<uint32_t> shapeIndices;       // In particle indices: segments (2 each), or triangles / surface triangles (3 each), for the shape descriptions
		std::vector<uint32_t> surfaceParticles;   // Volumetric with surfaceTriangles: the particles the surface triangles use, in index order
	};
}