#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	namespace Utilities { struct TetrahedralMesh; }

	/**
	 * @brief The result of building a volumetric softbody.
	 * @ingroup Softbodies
	 */
	enum class VolumetricBuildResult : uint8_t
	{
		Success,			   ///< The body was built.
		TooFewTetrahedra,      ///< No tetrahedron.
		IndexOutOfRange,       ///< A tetrahedron uses a vertex that doesn't exist.
		InvalidSubMesh,        ///< A submesh is past the tetrahedra or overlaps another.
		OptionCountMismatch,   ///< `submeshMasses` or `submeshMaterials` isn't empty and doesn't have one entry per submesh.
		InvalidMass,           ///< A mass isn't positive.
		NoVolume               ///< Uniform mass on tetrahedra that have no volume.
	};

	/**
	 * @brief How submeshes join on shared vertices.
	 * @ingroup Softbodies
	 */
	enum class SubMeshConnection : uint8_t
	{
		Weld,   ///< One particle per shared vertex, so the submeshes stay one piece.
		Glue    ///< Each submesh gets its own particles, joined by zero-length distance constraints that can be weakened or removed later.
	};

	/**
	 * @brief A submesh: the tetrahedra `[first, first + count)` of the input.
	 * @ingroup Softbodies
	 */
	struct TetrahedronRange
	{
		int first = 0;	///< The first tetrahedron.
		int count = 0;	///< The number of tetrahedra.
	};

	/**
	 * @brief Options for VolumetricSoftbodyBuilder.
	 * @ingroup Softbodies
	 */
	struct VolumetricBuildOptions
	{
		float mass = 1.0f;                                          ///< The whole body's mass, when `submeshMasses` is empty.
		MassDistribution distribution = MassDistribution::Uniform;	///< How the mass is spread over the particles.
		Collections::Span<float> submeshMasses;                     ///< A mass per submesh, used instead of `mass`. Empty uses `mass`.

		bool edgeConstraints = true;                                ///< Whether to add a distance constraint per tetrahedron edge.
		bool volumeConstraints = true;                              ///< Whether to add a volume constraint per tetrahedron.
		bool elasticityConstraints = false;                         ///< Whether to add an elasticity constraint per tetrahedron that has volume.
		bool fixInvertedTetrahedra = true;                          ///< Whether to swap two corners of tetrahedra with negative volume.

		Collections::Span<int> submeshMaterials;                    ///< A material per submesh. Empty uses material 0. An edge two submeshes share takes the lower material.
		SubMeshConnection connection = SubMeshConnection::Weld;		///< How submeshes join where they share vertices.
		int glueMaterialIndex = 0;                                  ///< The material of the Glue constraints.

		bool surfaceTriangles = true;                               ///< Whether to output the outward-facing surface triangles and their particles.
	};

	/**
	 * @brief Builds volumetric softbodies from tetrahedral meshes.
	 *
	 * On success the description's particles, constraints and groups are replaced; on failure it's left unchanged.
	 * Each submesh becomes a particle group. Use SoftbodyBuildOutput::shapeIndices for a SoftbodyTrianglesShapeDescription,
	 * or SoftbodyBuildOutput::surfaceParticles for a SoftbodyParticlesShapeDescription.
	 * @ingroup Softbodies
	 */
	class QUANTA_API VolumetricSoftbodyBuilder
	{
	public:
		/**
		 * @brief Builds a body from tetrahedra.
		 *
		 * Particles follow vertex order, then come the Glue copies. Vertices no tetrahedron uses get no particle.
		 * With Glue, SoftbodyBuildOutput::particleOfVertex maps a shared vertex to its particle in the first submesh that uses it.
		 *
		 * @param vertices The vertices, relative to the body's spawn pose.
		 * @param tetrahedra 4 vertex indices per tetrahedron.
		 * @param subMeshes The submeshes. Empty makes one covering every tetrahedron. Tetrahedra outside every submesh are left out.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each vertex's particle, the surface triangles and their particles.
		 * @return The result.
		 */
		static VolumetricBuildResult Build(Collections::Span<Math::Vector3> vertices, Collections::Span<uint32_t> tetrahedra, Collections::Span<TetrahedronRange> subMeshes,
			const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		/**
		 * @brief Builds a body from an imported mesh, with its submeshes.
		 *
		 * The mesh's vertex sets become particle groups after the submesh groups: vertex set `i` is group
		 * `max(1, mesh.subMeshes.size()) + i`, with every Glue copy of its vertices.
		 *
		 * @param mesh The mesh, from Utilities::ImportTetrahedralMeshFromMshFile.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each vertex's particle, the surface triangles and their particles.
		 * @return The result.
		 */
		static VolumetricBuildResult Build(const Utilities::TetrahedralMesh& mesh, const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		/**
		 * @brief Builds a box centered on the origin, made of cells of 5 tetrahedra each.
		 *
		 * Vertex (x, y, z) is index `(z * (resolutionY + 1) + y) * (resolutionX + 1) + x`.
		 *
		 * @param size The box's full size.
		 * @param resolutionX The number of cells along X. At least 1.
		 * @param resolutionY The number of cells along Y. At least 1.
		 * @param resolutionZ The number of cells along Z. At least 1.
		 * @param options The options.
		 * @param outDesc The description to fill.
		 * @param output Optional: gets each vertex's particle, the surface triangles and their particles.
		 * @return The result.
		 */
		static VolumetricBuildResult BuildBox(const Math::Vector3& size, int resolutionX, int resolutionY, int resolutionZ,
			const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}