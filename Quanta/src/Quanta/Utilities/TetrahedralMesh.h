#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace Quanta::Utilities
{
	// A range of tetrahedra, e.g. one physical volume of a .msh file.
	struct TetrahedralSubMesh
	{
		int firstTetrahedron = 0;
		int tetrahedronCount = 0;
		std::string name;          // The physical volume's name; empty if it has none
		int physicalTag = -1;      // -1 if it has none
	};

	// A named set of vertices from a surface, curve or point physical group.
	struct TetrahedralVertexSet
	{
		std::string name;
		int dimension = 0;                // 0 points, 1 curves, 2 surfaces
		int physicalTag = -1;
		std::vector<uint32_t> vertices;   // Sorted, no duplicates
	};

	struct QUANTA_API TetrahedralMesh
	{
		std::vector<Math::Vector3> vertices;
		std::vector<uint32_t> tetrahedra;              // 4 per tetrahedron, grouped by submesh
		std::vector<TetrahedralSubMesh> subMeshes;     // Disjoint, covering all tetrahedra
		std::vector<TetrahedralVertexSet> vertexSets;

		int FindSubMesh(std::string_view name) const;     // -1 if none
		int FindVertexSet(std::string_view name) const;   // -1 if none
	};

	enum class UpAxis : uint8_t { Y, Z };

	struct MshImportOptions
	{
		float scaleFactor = 1.0f;
		UpAxis upAxis = UpAxis::Y;                    // Z rotates the mesh so the file's +Z becomes +Y
		bool flipWinding = false;                     // For files written with the other handedness

		enum class SubMeshSource : uint8_t
		{
			PhysicalGroups,       // One per physical volume; entities in several take the first, entities in none share one unnamed submesh
			ElementaryEntities,   // One per geometric volume
			None                  // One for everything
		};
		SubMeshSource subMeshSource = SubMeshSource::PhysicalGroups;

		bool importVertexSets = true;                 // Surface, curve and point physical groups -> vertex sets
	};

	struct MshImportReport
	{
		std::string error;                            // Empty on success
		int skippedElements = 0;                      // Volume elements that aren't tetrahedra (hexahedra, prisms, pyramids, ...)
		int skippedSections = 0;                      // $NodeData, $ElementData, $Periodic, $PartitionedEntities, ...
	};

	struct SoftbodyConversionOptions
	{
		/// <summary>
		/// Defines how to assign each particle's mass.
		/// </summary>
		enum class MassDistribution
		{
			/// <summary>
			/// All particles of a submesh have the same mass
			/// </summary>
			ParticleBased,

			/// <summary>
			/// Each particle mass is calculated so that the submesh
			/// has a uniform mass distribution.
			/// </summary>
			Uniform
		};

		/// <summary>
		/// Defines how two submeshes are connected together.
		/// </summary>
		enum class SubMeshConnection
		{
			/// <summary>
			/// One particle per intersection vertex.
			/// 
			/// Use this option if the softbody will remain as 1 object during the simulation.
			/// </summary>
			Weld,

			/// <summary>
			/// The particles at the intersection vertices
			/// are duplicated and connected with 0-length
			/// distance constraints.
			/// 
			/// Use this option if you plan to separate the submeshes during the simulation
			/// by destroying the connection.
			/// </summary>
			Glue
		};

		std::vector<float> massPerSubmesh = {};

		MassDistribution massDistribution;

		SubMeshConnection subMeshConnection;
	};

	// Reads Gmsh .msh 4.1 files, ASCII or binary. Second-order tetrahedra keep their corners.
	bool QUANTA_API ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, MshImportReport* report = nullptr);

	bool QUANTA_API ConvertTetrahedralMeshToSoftbody(const TetrahedralMesh& tetMesh, SoftbodyDescription& outSoftbody, const SoftbodyConversionOptions& options);
}