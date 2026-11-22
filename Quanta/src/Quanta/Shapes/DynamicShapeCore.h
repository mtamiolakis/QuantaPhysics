#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>
#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Simd/Float4.h>
#include <Quanta/Simd/Bounds4.h>

#include <vector>
#include <algorithm>
#include <cmath>

namespace Quanta
{
	// A dynamic shape, is a shape where the topology of it changes at runtime (for example shapes for softbodies)
	// What every dynamic shape shares: which body's particles it uses, and where they are now.
	struct DynamicShapeCore
	{
		SoftbodyHandle body;
		ColliderHandle collider;
		float radius = 0.0f;                        // Points: their radius. Segments: the tube. Triangles: the skin.
		bool selfCollision = false;
		uint8_t attachedVersion = 0;				// The topology version of the body this uses. (If not the same as the body's topology, we should update the shape's topology)

		std::vector<uint32_t> vertices;				// The particle indices, this shape uses.
		std::vector<Math::Vector3> packed;          // Their particle positions packed.
		std::vector<Math::Vector3> packedPrevious;  // Their positions at the start of the substep: for the crossing test.
		float maxDisplacement = 0.0f;               // The most any of them moved this substep.

		Math::Bounds bounds = Math::Bounds::Zero(); // Broad phase bounds.
		bool accelStale = true;                     // Is the internal acceleration structure old? If yes it needs to be updated, before queries.

		// Leaf i is packed point i, as a box of the shape's radius.
		Collections::BoundingVolumeHierarchy pointTree;
		float pointTreeBuiltCost = 0.0f;            // The tree's cost right after its last build

		static constexpr float kPointTreeRebuildRatio = 1.5f;   // Rebuild when quality is 50% worse than right after a build.

		void Pack(const SoftbodyView& view)
		{
			packed.resize(vertices.size());
			for (size_t i = 0; i < vertices.size(); i++)
				packed[i] = view.positions[vertices[i]];
		}

		// Call after Pack: the displacement compares the current positions with the previous ones.
		void PackPrevious(const SoftbodyView& view)
		{
			packedPrevious.resize(vertices.size());

			float maxDisplacementSqr = 0.0f;
			for (size_t i = 0; i < vertices.size(); i++)
			{
				packedPrevious[i] = view.prevPositions[vertices[i]];
				maxDisplacementSqr = std::max(maxDisplacementSqr, (packed[i] - packedPrevious[i]).LengthSqr());
			}

			maxDisplacement = std::sqrt(maxDisplacementSqr);
		}

		// Call after Pack: refits the point tree or rebuilds it when quality dropped.
		void UpdatePointTree()
		{
			const int count = (int)packed.size();
			if (count == 0)
			{
				pointTree.Clear();
				pointTreeBuiltCost = 0.0f;
				return;
			}

			if (pointTree.LeafCount() != count)
			{
				BuildPointTree();
				return;
			}

			pointTree.Refit([this](int point, Math::Vector3& min, Math::Vector3& max)
				{
					min = packed[point];
					max = packed[point];
					min -= radius;
					max += radius;
				});

			if (pointTree.ComputeCost() > kPointTreeRebuildRatio * pointTreeBuiltCost)
				BuildPointTree();
		}

		// Calls f(point) for every point whose radius box overlaps the bounds. f may return false to stop.
		template <typename F>
		void QueryPointTree(const Math::Bounds& bounds, F&& f) const
		{
			pointTree.Query(Simd::Bounds4::FromBounds(bounds), [&](int point) { return f((uint32_t)point); });
		}

		// Bounds of the packed positions and of where each vertex will be after 'dt', grown by the radius.
		void ComputeBounds(const SoftbodyView& view, float dt)
		{
			if (packed.empty())
			{
				bounds = Math::Bounds::Zero();
				return;
			}

			bounds = Math::Bounds(packed[0], Math::Vector3::Zero());
			for (size_t i = 0; i < packed.size(); i++)
			{
				bounds.Encapsulate(packed[i]);
				if (dt > 0.0f)
					bounds.Encapsulate(packed[i] + dt * view.velocities[vertices[i]]);
			}

			bounds.min -= radius;
			bounds.max += radius;
		}

	private:
		void BuildPointTree()
		{
			const Math::Vector3 extent(radius, radius, radius);
			pointTree.Build((int)packed.size(), [&](int point)
				{
					return Simd::Bounds4::FromBounds(Math::Bounds(packed[point], extent));
				});
			pointTreeBuiltCost = pointTree.ComputeCost();
		}
	};
}