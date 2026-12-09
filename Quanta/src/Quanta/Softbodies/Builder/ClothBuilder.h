#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	enum class ClothResult : uint8_t
	{
		Success,
		TooFewTriangles,        // Fewer than 3 vertices or no triangle
		IndexOutOfRange,        // A triangle index is invalid
		NoArea,                 // Uniform mass on triangles that all have zero area
		MaterialCountMismatch   // triangleMaterials isn't empty and doesn't have one entry per triangle
	};

	struct ClothOptions
	{
		float mass = 1.0f;                                          // kg, the whole cloth
		MassDistribution distribution = MassDistribution::Uniform;
		bool bendConstraints = true;                                // A dihedral bend constraint across every edge two triangles share, at its current angle
		Collections::Span<int> triangleMaterials;                   // One per triangle, empty for material 0. An edge takes the lowest of its triangles'
	};

	// Builds cloth from a triangle mesh: a particle per used vertex, a distance constraint per edge.
	class QUANTA_API ClothBuilder
	{
	public:
		// Particles follow vertex order. Vertices no triangle uses are left out.
		// Replaces outDesc's particles and constraints. 'output' gets each vertex's particle and the triangles in particle indices.
		static ClothResult Build(Collections::Span<Math::Vector3> vertices, Collections::Span<uint32_t> indices, const ClothOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		// A flat grid in the XZ plane centered on the origin, 'width' along X and 'length' along Z, facing +Y.
		// Vertex (column, row) is particle row * (columns + 1) + column. Two triangles per cell, row by row, for triangleMaterials.
		static ClothResult BuildGrid(float width, float length, int columns, int rows, const ClothOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}