#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace Quanta::Utilities
{
	/**
	 * @brief A range of a mesh's tetrahedra, like one physical volume of a .msh file.
	 * @ingroup Softbodies
	 */
	struct TetrahedralSubMesh
	{
		int firstTetrahedron = 0;	///< The first tetrahedron.
		int tetrahedronCount = 0;	///< The number of tetrahedra.
		std::string name;          ///< The physical volume's name. Empty if it has none.
		int physicalTag = -1;      ///< The physical volume's tag. -1 if it has none.
	};

	/**
	 * @brief A named set of vertices, from a surface, curve or point physical group of a .msh file.
	 * @ingroup Softbodies
	 */
	struct TetrahedralVertexSet
	{
		std::string name;					///< The physical group's name.
		int dimension = 0;                	///< The physical group's dimension: 0 for points, 1 for curves, 2 for surfaces.
		int physicalTag = -1;				///< The physical group's tag.
		std::vector<uint32_t> vertices;   	///< The vertices' indices, sorted and without duplicates.
	};

	/**
	 * @brief A tetrahedral mesh, the input of VolumetricSoftbodyBuilder.
	 *
	 * Load one with ImportTetrahedralMeshFromMshFile.
	 * @ingroup Softbodies
	 */
	struct QUANTA_API TetrahedralMesh
	{
		std::vector<Math::Vector3> vertices;			///< The vertices.
		std::vector<uint32_t> tetrahedra;              ///< 4 vertex indices per tetrahedron, grouped by submesh.
		std::vector<TetrahedralSubMesh> subMeshes;     ///< The submeshes. They don't overlap and cover every tetrahedron.
		std::vector<TetrahedralVertexSet> vertexSets;	///< The named vertex sets.

		/**
		 * @brief Finds a submesh by name.
		 * @param name The name.
		 * @return The submesh's index, or -1 if there's none.
		 */
		int FindSubMesh(std::string_view name) const;

		/**
		 * @brief Finds a vertex set by name.
		 * @param name The name.
		 * @return The vertex set's index, or -1 if there's none.
		 */
		int FindVertexSet(std::string_view name) const;
	};

	/**
	 * @brief The axis that points up in a mesh file.
	 * @ingroup Softbodies
	 */
	enum class UpAxis : uint8_t
	{
		Y,	///< +Y is up.
		Z	///< +Z is up. The mesh is rotated so it becomes +Y.
	};

	/**
	 * @brief Options for ImportTetrahedralMeshFromMshFile.
	 * @ingroup Softbodies
	 */
	struct MshImportOptions
	{
		float scaleFactor = 1.0f;					///< Scales the vertices.
		UpAxis upAxis = UpAxis::Y;                  ///< The axis that points up in the file.
		bool flipWinding = false;                   ///< Whether to flip the elements, for files written with the other handedness.

		/** @brief Where the submeshes come from. */
		enum class SubMeshSource : uint8_t
		{
			PhysicalGroups,       ///< One per physical volume. An element in several takes the first; elements in none share one unnamed submesh.
			ElementaryEntities,   ///< One per geometric volume.
			None                  ///< One for everything.
		};
		SubMeshSource subMeshSource = SubMeshSource::PhysicalGroups;	///< Where the submeshes come from.

		bool importVertexSets = true;                 ///< Whether to import surface, curve and point physical groups as vertex sets.
	};

	/**
	 * @brief What ImportTetrahedralMeshFromMshFile reports besides the mesh.
	 * @ingroup Softbodies
	 */
	struct MshImportReport
	{
		std::string error;                            ///< Why the import failed. Empty on success.
		int skippedElements = 0;                      ///< The number of volume elements that aren't tetrahedra, like hexahedra, prisms and pyramids.
		int skippedSections = 0;                      ///< The number of unsupported sections, like `$NodeData` and `$Periodic`.
	};

	/**
	 * @brief Imports a tetrahedral mesh from a Gmsh .msh 4.1 file, ASCII or binary.
	 *
	 * Second-order tetrahedra keep only their corners.
	 *
	 * @param filePath The file's path.
	 * @param options The options.
	 * @param outMesh Gets the mesh. Left unchanged on failure.
	 * @param report Optional: gets the error and what was skipped.
	 * @return `true` if the import succeeded, `false` otherwise.
	 * @ingroup Softbodies
	 */
	bool QUANTA_API ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, MshImportReport* report = nullptr);
}