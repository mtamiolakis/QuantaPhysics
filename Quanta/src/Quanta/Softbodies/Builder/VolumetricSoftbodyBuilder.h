#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	namespace Utilities { struct TetrahedralMesh; }

	enum class VolumetricBuildResult : uint8_t
	{
		Success,
		TooFewTetrahedra,      // No tetrahedron
		IndexOutOfRange,       // A tetrahedron uses a vertex that doesn't exist
		InvalidSubMesh,        // A range is past the tetrahedra or overlaps another
		OptionCountMismatch,   // submeshMasses or submeshMaterials doesn't have one entry per submesh
		InvalidMass,           // A mass isn't positive
		NoVolume               // Uniform mass on tetrahedra that have no volume
	};

	// How submeshes join where they share vertices.
	enum class SubMeshConnection : uint8_t
	{
		Weld,   // One particle per shared vertex: the submeshes stay one piece
		Glue    // Each submesh gets its own copies, joined by zero-length distance constraints that can be weakened or removed
	};

	// Tetrahedra [first, first + count) of the input.
	struct TetrahedronRange
	{
		int first = 0;
		int count = 0;
	};

	struct VolumetricBuildOptions
	{
		float mass = 1.0f;                                          // kg, the whole body, when submeshMasses is empty
		MassDistribution distribution = MassDistribution::Uniform;
		Collections::Span<float> submeshMasses;                     // Optional: kg per submesh, instead of 'mass'

		bool edgeConstraints = true;                                // A distance constraint per unique tetrahedron edge
		bool volumeConstraints = true;                              // A volume constraint per tetrahedron
		bool elasticityConstraints = false;                         // A Neo-Hookean elasticity constraint per tetrahedron with volume
		bool fixInvertedTetrahedra = true;                          // Swap two corners of tetrahedra with negative volume

		Collections::Span<int> submeshMaterials;                    // Optional: a material per submesh, empty for material 0. A shared edge takes the lower one
		SubMeshConnection connection = SubMeshConnection::Weld;
		int glueMaterialIndex = 0;                                  // The material of the Glue constraints

		bool surfaceTriangles = true;                               // Fill the output's shapeIndices with the outward surface triangles, and surfaceParticles with their particles
	};

	// Builds volumetric softbodies from tetrahedral meshes.
	class QUANTA_API VolumetricSoftbodyBuilder
	{
	public:
		// 'tetrahedra' holds 4 vertex indices each. No submeshes means one covering every tetrahedron; tetrahedra outside every submesh are left out.
		// A particle per vertex a tetrahedron uses, in vertex order, then the Glue copies. Each submesh becomes a particle group.
		// Replaces outDesc's particles and constraints. With Glue, particleOfVertex maps a shared vertex to its particle in the first submesh using it.
		static VolumetricBuildResult Build(Collections::Span<Math::Vector3> vertices, Collections::Span<uint32_t> tetrahedra, Collections::Span<TetrahedronRange> subMeshes,
			const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		// The same from an imported mesh, with its submeshes. Its vertex sets become particle groups after the submesh groups:
		// vertex set i is group max(1, mesh.subMeshes.size()) + i, with every Glue copy of its vertices.
		static VolumetricBuildResult Build(const Utilities::TetrahedralMesh& mesh, const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);

		// A box of 'size' (m) centered on the origin, of resolutionX * resolutionY * resolutionZ cubes of 5 tetrahedra each.
		// Vertex (x, y, z) is index (z * (resolutionY + 1) + y) * (resolutionX + 1) + x.
		static VolumetricBuildResult BuildBox(const Math::Vector3& size, int resolutionX, int resolutionY, int resolutionZ,
			const VolumetricBuildOptions& options, SoftbodyDescription& outDesc, SoftbodyBuildOutput* output = nullptr);
	};
}