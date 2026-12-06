#include <qtpch.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include "TetrahedralMesh.h"

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <unordered_map>

namespace Quanta::Utilities
{
	namespace
	{
		// Reads text tokens and, in binary sections, raw values.
		class MshReader
		{
		public:
			explicit MshReader(const std::string& data) : data(data) {}

			bool binary = false;
			size_t sizeTSize = 8;
			bool failed = false;

			bool AtEnd() const { return position >= data.size(); }

			// A count no larger than the file, so a corrupt one can't allocate gigabytes.
			bool Plausible(uint64_t count) const { return count <= data.size(); }

			// The rest of the line, without its line ending.
			std::string_view ReadLine()
			{
				const size_t end = data.find('\n', position);
				const size_t lineEnd = end == std::string::npos ? data.size() : end;

				std::string_view line(data.data() + position, lineEnd - position);
				position = end == std::string::npos ? data.size() : end + 1;

				if (!line.empty() && line.back() == '\r')
					line.remove_suffix(1);

				return line;
			}

			// Moves past the line that starts with 'tag'.
			bool SkipPast(const std::string& tag)
			{
				for (size_t found = data.find(tag, position); found != std::string::npos; found = data.find(tag, found + 1))
				{
					if (found == 0 || data[found - 1] == '\n')
					{
						position = found;
						ReadLine();
						return true;
					}
				}

				return false;
			}

			template <typename T>
			T Text()
			{
				while (position < data.size() && std::isspace((unsigned char)data[position]))
					position++;

				const size_t start = position;
				while (position < data.size() && !std::isspace((unsigned char)data[position]))
					position++;

				T value{};
				const char* first = data.data() + start;
				const char* last = data.data() + position;
				const std::from_chars_result result = std::from_chars(first, last, value);
				if (first == last || result.ec != std::errc() || result.ptr != last)
					failed = true;

				return value;
			}

			std::string Quoted()
			{
				const size_t open = data.find('"', position);
				const size_t close = open == std::string::npos ? open : data.find('"', open + 1);
				if (close == std::string::npos)
				{
					failed = true;
					return {};
				}

				position = close + 1;
				return data.substr(open + 1, close - open - 1);
			}

			template <typename T>
			T Raw()
			{
				T value{};
				if (position + sizeof(T) > data.size())
				{
					failed = true;
					return value;
				}

				std::memcpy(&value, data.data() + position, sizeof(T));
				position += sizeof(T);
				return value;
			}

			int Int() { return binary ? Raw<int32_t>() : Text<int>(); }
			double Double() { return binary ? Raw<double>() : Text<double>(); }

			uint64_t Size()
			{
				if (!binary)
					return Text<uint64_t>();

				return sizeTSize == 8 ? Raw<uint64_t>() : Raw<uint32_t>();
			}

		private:
			const std::string& data;
			size_t position = 0;
		};

		// Node tag -> vertex: an array when the tags are dense, a hash map otherwise.
		class NodeIndex
		{
		public:
			void Reset(uint64_t minTag, uint64_t maxTag, uint64_t nodeCount)
			{
				this->minTag = minTag;
				dense.clear();
				sparse.clear();

				if (maxTag >= minTag && maxTag - minTag < 2 * nodeCount + 1024)
					dense.assign((size_t)(maxTag - minTag + 1), kNone);
			}

			void Add(uint64_t tag, uint32_t vertex)
			{
				if (tag >= minTag && tag - minTag < dense.size())
					dense[(size_t)(tag - minTag)] = vertex;
				else
					sparse[tag] = vertex;
			}

			bool Find(uint64_t tag, uint32_t& outVertex) const
			{
				if (tag >= minTag && tag - minTag < dense.size() && dense[(size_t)(tag - minTag)] != kNone)
				{
					outVertex = dense[(size_t)(tag - minTag)];
					return true;
				}

				const auto found = sparse.find(tag);
				if (found == sparse.end())
					return false;

				outVertex = found->second;
				return true;
			}

		private:
			static constexpr uint32_t kNone = 0xFFFFFFFFu;

			uint64_t minTag = 0;
			std::vector<uint32_t> dense;
			std::unordered_map<uint64_t, uint32_t> sparse;
		};

		// Nodes per element of a Gmsh element type, 0 for types we don't know.
		int MshElementNodeCount(int type)
		{
			static constexpr int kNodes[] = { 0, 2, 3, 4, 4, 8, 6, 5, 3, 6, 9, 10, 27, 18, 14, 1, 8, 20, 15, 13, 9, 10, 12, 15, 15, 21, 4, 5, 6, 20, 35, 56 };
			return type > 0 && type < (int)std::size(kNodes) ? kNodes[type] : 0;
		}

		constexpr int kMshTetrahedron = 4;
		constexpr int kMshTetrahedron10 = 11;

		// The tetrahedra of one element block, before they're grouped by submesh.
		struct TetrahedronBlock
		{
			int subMeshKey;
			std::vector<uint32_t> corners;
		};
	}

	int TetrahedralMesh::FindSubMesh(std::string_view name) const
	{
		for (size_t i = 0; i < subMeshes.size(); i++)
		{
			if (subMeshes[i].name == name)
				return (int)i;
		}

		return -1;
	}

	int TetrahedralMesh::FindVertexSet(std::string_view name) const
	{
		for (size_t i = 0; i < vertexSets.size(); i++)
		{
			if (vertexSets[i].name == name)
				return (int)i;
		}

		return -1;
	}

	bool ImportTetrahedralMeshFromMshFile(const std::string& filePath, const MshImportOptions& options, TetrahedralMesh& outMesh, MshImportReport* report)
	{
		MshImportReport localReport;
		MshImportReport& r = report != nullptr ? *report : localReport;
		r = {};

		const auto fail = [&r](const std::string& message) { r.error = message; return false; };

		std::ifstream file(filePath, std::ios::binary);
		if (!file)
			return fail("Couldn't open " + filePath);

		const std::string data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
		MshReader in(data);

		std::map<std::pair<int, int>, std::string> names;              // (dimension, physical tag) -> name
		std::map<std::pair<int, int>, std::vector<int>> entityGroups;  // (dimension, entity tag) -> physical tags
		std::map<std::pair<int, int>, int> vertexSetOf;                // (dimension, physical tag) -> vertex set

		std::vector<Math::Vector3> vertices;
		std::vector<TetrahedralVertexSet> vertexSets;
		std::vector<TetrahedronBlock> blocks;
		NodeIndex nodes;

		bool hasFormat = false;
		bool hasNodes = false;

		const auto subMeshKey = [&](int entityTag)
		{
			switch (options.subMeshSource)
			{
			case MshImportOptions::SubMeshSource::PhysicalGroups:
			{
				const auto groups = entityGroups.find({ 3, entityTag });
				return groups != entityGroups.end() ? groups->second[0] : -1;
			}
			case MshImportOptions::SubMeshSource::ElementaryEntities:
				return entityTag;
			default:
				return 0;
			}
		};

		const auto vertexSet = [&](int dimension, int physicalTag)
		{
			const auto found = vertexSetOf.find({ dimension, physicalTag });
			if (found != vertexSetOf.end())
				return found->second;

			TetrahedralVertexSet set;
			set.dimension = dimension;
			set.physicalTag = physicalTag;

			const auto name = names.find({ dimension, physicalTag });
			if (name != names.end())
				set.name = name->second;

			vertexSets.push_back(std::move(set));
			vertexSetOf[{ dimension, physicalTag }] = (int)vertexSets.size() - 1;
			return (int)vertexSets.size() - 1;
		};

		while (!in.AtEnd())
		{
			const std::string_view line = in.ReadLine();
			if (line.empty() || line[0] != '$')
				continue;

			const std::string section(line.substr(1));

			if (section == "MeshFormat")
			{
				const double version = in.Text<double>();
				const int fileType = in.Text<int>();
				const int sizeTSize = in.Text<int>();

				if (in.failed || version < 4.05 || version > 4.15)
					return fail("Only .msh 4.1 is supported: re-save the file from Gmsh as Version 4 ASCII or binary");

				if (sizeTSize != 4 && sizeTSize != 8)
					return fail("Unsupported size_t size " + std::to_string(sizeTSize));

				in.binary = fileType == 1;
				in.sizeTSize = (size_t)sizeTSize;

				if (in.binary)
				{
					in.ReadLine();
					if (in.Raw<int32_t>() != 1)
						return fail("Big-endian .msh files aren't supported");
				}

				hasFormat = true;
			}
			else if (!hasFormat)
			{
				return fail("$" + section + " before $MeshFormat");
			}
			else if (section == "PhysicalNames")
			{
				// Always text, also in binary files
				const int count = in.Text<int>();
				for (int i = 0; i < count && !in.failed; i++)
				{
					const int dimension = in.Text<int>();
					const int tag = in.Text<int>();
					names[{ dimension, tag }] = in.Quoted();
				}
			}
			else if (section == "Entities")
			{
				uint64_t counts[4];
				for (uint64_t& count : counts)
					count = in.Size();

				for (int dimension = 0; dimension < 4 && !in.failed; dimension++)
				{
					for (uint64_t i = 0; i < counts[dimension] && !in.failed; i++)
					{
						const int tag = in.Int();
						for (int k = 0; k < (dimension == 0 ? 3 : 6); k++)   // Point position, or bounding box
							in.Double();

						const uint64_t groupCount = in.Size();
						std::vector<int> groups;
						for (uint64_t g = 0; g < groupCount && !in.failed; g++)
							groups.push_back(in.Int());

						if (dimension > 0)
						{
							const uint64_t boundaryCount = in.Size();
							for (uint64_t b = 0; b < boundaryCount && !in.failed; b++)
								in.Int();
						}

						if (!groups.empty())
							entityGroups[{ dimension, tag }] = std::move(groups);
					}
				}
			}
			else if (section == "Nodes")
			{
				const uint64_t blockCount = in.Size();
				const uint64_t nodeCount = in.Size();
				const uint64_t minTag = in.Size();
				const uint64_t maxTag = in.Size();

				if (in.failed || !in.Plausible(nodeCount))
					return fail("Couldn't read $Nodes");

				nodes.Reset(minTag, maxTag, nodeCount);
				vertices.reserve((size_t)nodeCount);

				const float scale = options.scaleFactor;
				std::vector<uint64_t> tags;

				for (uint64_t b = 0; b < blockCount && !in.failed; b++)
				{
					const int dimension = in.Int();
					in.Int();                                  // Entity tag
					const bool parametric = in.Int() != 0;
					const uint64_t count = in.Size();

					if (in.failed || !in.Plausible(count))
						return fail("Couldn't read $Nodes");

					tags.resize((size_t)count);
					for (uint64_t& tag : tags)
						tag = in.Size();

					for (const uint64_t tag : tags)
					{
						const float x = (float)in.Double() * scale;
						const float y = (float)in.Double() * scale;
						const float z = (float)in.Double() * scale;

						if (parametric)
						{
							for (int k = 0; k < dimension; k++)
								in.Double();
						}

						nodes.Add(tag, (uint32_t)vertices.size());
						vertices.push_back(options.upAxis == UpAxis::Z ? Math::Vector3(x, z, -y) : Math::Vector3(x, y, z));
					}
				}

				hasNodes = true;
			}
			else if (section == "Elements")
			{
				if (!hasNodes)
					return fail("$Elements before $Nodes");

				const uint64_t blockCount = in.Size();
				in.Size();   // Element count
				in.Size();   // Min element tag
				in.Size();   // Max element tag

				std::vector<int> sets;

				for (uint64_t b = 0; b < blockCount && !in.failed; b++)
				{
					const int dimension = in.Int();
					const int entityTag = in.Int();
					const int type = in.Int();
					const uint64_t count = in.Size();
					const int nodeCount = MshElementNodeCount(type);

					if (in.failed || !in.Plausible(count))
						return fail("Couldn't read $Elements");

					const bool tetrahedra = dimension == 3 && (type == kMshTetrahedron || type == kMshTetrahedron10);
					if (dimension == 3 && !tetrahedra)
						r.skippedElements += (int)count;

					if (nodeCount == 0)
					{
						// An unknown type can only be skipped by lines, so only in text files
						if (in.binary)
							return fail("Unsupported element type " + std::to_string(type) + " in a binary file");

						in.ReadLine();
						for (uint64_t e = 0; e < count && !in.AtEnd(); e++)
							in.ReadLine();

						continue;
					}

					sets.clear();
					if (options.importVertexSets && dimension < 3)
					{
						const auto groups = entityGroups.find({ dimension, entityTag });
						if (groups != entityGroups.end())
						{
							for (const int tag : groups->second)
								sets.push_back(vertexSet(dimension, tag));
						}
					}

					const size_t block = blocks.size();
					if (tetrahedra)
						blocks.push_back({ subMeshKey(entityTag), {} });

					for (uint64_t e = 0; e < count && !in.failed; e++)
					{
						in.Size();   // Element tag

						uint32_t corners[4] = {};
						for (int k = 0; k < nodeCount; k++)
						{
							const uint64_t tag = in.Size();
							if (in.failed)
								break;

							uint32_t vertex;
							if (!nodes.Find(tag, vertex))
								return fail("An element uses node " + std::to_string(tag) + ", which isn't in $Nodes");

							if (k < 4)
								corners[k] = vertex;   // Second-order elements list their corners first

							for (const int set : sets)
								vertexSets[set].vertices.push_back(vertex);
						}

						if (tetrahedra)
						{
							if (options.flipWinding)
								std::swap(corners[1], corners[2]);

							blocks[block].corners.insert(blocks[block].corners.end(), corners, corners + 4);
						}
					}
				}
			}
			else
			{
				r.skippedSections++;
			}

			if (in.failed)
				return fail("Couldn't read $" + section);

			if (!in.SkipPast("$End" + section))
				return fail("$" + section + " has no $End" + section);
		}

		// ---- Group the tetrahedra by submesh, in the order the submeshes first appear ----
		TetrahedralMesh mesh;
		mesh.vertices = std::move(vertices);

		std::vector<int> keys;
		for (const TetrahedronBlock& block : blocks)
		{
			if (!block.corners.empty() && std::find(keys.begin(), keys.end(), block.subMeshKey) == keys.end())
				keys.push_back(block.subMeshKey);
		}

		for (const int key : keys)
		{
			TetrahedralSubMesh subMesh;
			subMesh.firstTetrahedron = (int)(mesh.tetrahedra.size() / 4);

			for (const TetrahedronBlock& block : blocks)
			{
				if (block.subMeshKey == key)
					mesh.tetrahedra.insert(mesh.tetrahedra.end(), block.corners.begin(), block.corners.end());
			}

			subMesh.tetrahedronCount = (int)(mesh.tetrahedra.size() / 4) - subMesh.firstTetrahedron;

			if (options.subMeshSource == MshImportOptions::SubMeshSource::PhysicalGroups && key != -1)
			{
				subMesh.physicalTag = key;

				const auto name = names.find({ 3, key });
				if (name != names.end())
					subMesh.name = name->second;
			}

			mesh.subMeshes.push_back(std::move(subMesh));
		}

		if (mesh.tetrahedra.empty())
			return fail("The file has no tetrahedra");

		for (TetrahedralVertexSet& set : vertexSets)
		{
			std::sort(set.vertices.begin(), set.vertices.end());
			set.vertices.erase(std::unique(set.vertices.begin(), set.vertices.end()), set.vertices.end());
		}

		mesh.vertexSets = std::move(vertexSets);
		outMesh = std::move(mesh);
		return true;
	}
}