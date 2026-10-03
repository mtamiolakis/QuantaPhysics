#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Vector3.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>

#include <vector>
#include <assert.h>
#include <string>
#include <cctype>
#include <fstream>
#include <locale>
#include <sstream>
#include <unordered_map>

namespace Quanta::Utilities
{
	struct QUANTA_API TetrahedralSubMeshDescriptor
	{
		/// <summary>
		/// Index of the first vertex of this submesh.
		/// </summary>
		int indexStart;

		/// <summary>
		/// The number of vertices this submesh has.
		/// </summary>
		int indexCount;
	};

	struct QUANTA_API TetrahedralMesh
	{
	private:
		std::vector<TetrahedralSubMeshDescriptor> subMeshDescriptors = {};

	public:
		std::vector<Quanta::Math::Vector3> vertices = {};

		std::vector<int> tetrahedra = {};

		size_t VertexCount() const;

		size_t TetrahedraCount() const;

		size_t SubMeshCount() const;

		void SetSubMeshCount(int count);

		void SetSubMesh(int index, const TetrahedralSubMeshDescriptor& desc);

		const TetrahedralSubMeshDescriptor& GetSubMesh(int index) const;
	};

	struct QUANTA_API MshImportOptions
	{
		/// Scale to be applied to the mesh.
		float scaleFactor = 1.0f;

		/// Group tetrahedra into submeshes by elementary entity.
		/// If disabled, all tetrahedra end up in a single submesh.
		bool importSubMeshes = true;

		/// Swap two vertices of every tetrahedron (flips the sign of its volume).
		bool flipWinding = false;
	};

	struct TetrahedronData
	{
		int elementaryEntity = 0;
		long long nodeIds[4] = {};            // node IDs as written in the file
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

	constexpr int kMshTetrahedronType = 4;

	bool QUANTA_API ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, std::string* outError);

	bool QUANTA_API ConvertTetrahedralMeshToSoftbody(const TetrahedralMesh& tetMesh, SoftbodyDescription& outSoftbody, const SoftbodyConversionOptions& options);
}