#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>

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
	};
}