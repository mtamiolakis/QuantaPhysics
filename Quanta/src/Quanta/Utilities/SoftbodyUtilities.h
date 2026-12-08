#pragma once

#include <Quanta/Softbodies/SoftbodyView.h>

#include <algorithm>
#include <Quanta/Diagnostics/Assert.h>
#include <cstdint>
#include <vector>

namespace Quanta::Utilities
{
	// The surface triangles of a softbody, taken from the faces of the tetrahedral constraints
	// Wound outwards: (b - a) x (c - a) points out. Appends triangles to 'outTriangles', without clearing the list.
	inline void ComputeSurfaceTriangles(const SoftbodyView& view, std::vector<uint32_t>& outTriangles)
	{
		using Math::Vector3;

		struct Face
		{
			uint64_t key;       // The three particles, sorted and packed: the same for every winding of the face
			uint32_t a, b, c;   // Wound outwards, as seen from the tetrahedron it came from
		};

		// Face key
		auto makeKey = [](uint32_t a, uint32_t b, uint32_t c) -> uint64_t
			{
				if (a > b) std::swap(a, b);
				if (b > c) std::swap(b, c);
				if (a > b) std::swap(a, b);
				return ((uint64_t)a << 42) | ((uint64_t)b << 21) | (uint64_t)c;
			};

		// Every face of every tetrahedron.
		std::vector<Face> faces;
		faces.reserve(view.tetrahedra.Size() * 4);

		for (size_t t = 0; t < view.tetrahedra.Size(); t++)
		{
			// TODO: when we remove tetrahedra at runtime, we may skip them here, to rebuild the collision from the current ones.

			const uint32_t* tet = &view.tetrahedra[t];

			// Each face, and the particle it leaves out.
			const uint32_t sides[4][4] =
			{
				{ tet[0], tet[1], tet[2], tet[3] },
				{ tet[0], tet[1], tet[3], tet[2] },
				{ tet[0], tet[2], tet[3], tet[1] },
				{ tet[1], tet[2], tet[3], tet[0] },
			};

			for (const auto& side : sides)
			{
				uint32_t a = side[0], b = side[1], c = side[2];

				// Ensure normal points outwards
				const Vector3& pa = view.positions[a];
				const Vector3 normal = Vector3::Cross(view.positions[b] - pa, view.positions[c] - pa);
				if (Vector3::Dot(normal, view.positions[side[3]] - pa) > 0.0f)
					std::swap(b, c);

				faces.push_back(Face{ makeKey(a, b, c), a, b, c });
			}
		}

		// Sorted by face keys.
		std::sort(faces.begin(), faces.end(), [](const Face& l, const Face& r) { return l.key < r.key; });

		for (size_t i = 0; i < faces.size(); )
		{
			size_t j = i + 1;
			while (j < faces.size() && faces[j].key == faces[i].key)
				j++;

			QT_ASSERT(j - i <= 2, "A face shared by more than two tetrahedra: the mesh is broken");

			if (j - i == 1)
			{
				outTriangles.push_back(faces[i].a);
				outTriangles.push_back(faces[i].b);
				outTriangles.push_back(faces[i].c);
			}

			i = j;
		}
	}

	// The particles the triangles use, each once, in index order. 
	// Appends to out without clearing first.
	inline void ComputeTriangleParticles(const std::vector<uint32_t>& triangles, size_t particleCount, std::vector<uint32_t>& outParticles)
	{
		std::vector<bool> used(particleCount, false);
		for (const uint32_t index : triangles)
			used[index] = true;

		for (uint32_t i = 0; i < (uint32_t)particleCount; i++)
			if (used[i])
				outParticles.push_back(i);
	}

	// The average length of the triangles' edges.
	inline float ComputeAverageEdgeLength(const SoftbodyView& view, const std::vector<uint32_t>& triangles)
	{
		if (triangles.empty())
			return 0.0f;

		float sum = 0.0f;
		for (size_t t = 0; t + 2 < triangles.size(); t += 3)
		{
			const Math::Vector3& a = view.positions[triangles[t]];
			const Math::Vector3& b = view.positions[triangles[t + 1]];
			const Math::Vector3& c = view.positions[triangles[t + 2]];
			sum += Math::Vector3::Distance(a, b) + Math::Vector3::Distance(b, c) + Math::Vector3::Distance(c, a);
		}

		return sum / (float)triangles.size();
	}
}