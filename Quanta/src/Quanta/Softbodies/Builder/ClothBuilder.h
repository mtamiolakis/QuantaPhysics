#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	/**
	 * @brief The result of building cloth.
	 * @ingroup Softbodies
	 */
	enum class ClothResult : uint8_t
	{
		Success,				///< The cloth was built.
		TooFewTriangles,        ///< Fewer than 3 vertices or no triangle.
		IndexOutOfRange,        ///< A triangle uses a vertex that doesn't exist.
		NoArea,                 ///< Uniform mass on triangles that all have zero area.
		MaterialCountMismatch   ///< `triangleMaterials` isn't empty and doesn't have one entry per triangle.
	};

	/**
	 * @brief Options for ClothBuilder.
	 * @ingroup Softbodies
	 */
	struct ClothOptions
	{
		float mass = 1.0f;                                          ///< The whole cloth's mass.
		MassDistribution distribution = MassDistribution::Uniform;	///< How the mass is spread over the particles. With Uniform, a vertex used only by zero-area triangles is pinned.
		bool bendConstraints = true;                                ///< Whether to add a dihedral bend constraint across every edge two triangles share, at its current angle.
		Collections::Span<int> triangleMaterials;                   ///< A material per triangle. Empty uses material 0. An edge takes the lowest of its triangles' materials.
	};

	/**
	 * @brief Builds cloth from a triangle mesh: a particle per vertex, joined by a distance constraint per edge.
	 *
	 * On success the description's particles, constraints and groups are replaced, on failure it's left unchanged.
	 * Use SoftbodyBuildOutput::shapeIndices for a SoftbodyTrianglesShapeDescription.
	 * @ingroup Softbodies
	 */
	class QUANTA_API ClothBuilder
	{
	public:
		/**
		 * @brief Builds cloth from a triangle mesh.
		 *
		 * Particles follow vertex order. Vertices no triangle uses get no particle.
		 * Vertices that share a position stay separate particles, so weld UV seams first.
		 *
		 * @param vertices The vertices, relative to the body's spawn pose.
		 * @param indices 3 vertex indices per triangle.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each vertex's particle and the triangles in particle indices.
		 * @return The result.
		 */
		static ClothResult Build(Collections::Span<Math::Vector3> vertices, Collections::Span<uint32_t> indices, const ClothOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		/**
		 * @brief Builds a flat grid in the XZ plane, centered on the origin and facing +Y.
		 *
		 * Vertex (column, row) is particle `row * (columns + 1) + column`.
		 * Each cell has two triangles, ordered row by row, for `options.triangleMaterials`.
		 *
		 * @param width The size along X.
		 * @param length The size along Z.
		 * @param columns The number of cells along X. At least 1.
		 * @param rows The number of cells along Z. At least 1.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each vertex's particle and the triangles.
		 * @return The result.
		 */
		static ClothResult BuildGrid(float width, float length, int columns, int rows, const ClothOptions& options,
			SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}