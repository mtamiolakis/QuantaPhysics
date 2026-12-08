#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>
#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Simd/Float4.h>
#include <Quanta/Simd/Bounds4.h>

#include <cstdint>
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
		std::vector<uint32_t> pointOfParticle;		// Softbody particle index to this shape's point (index into vertices). UINT32_MAX if unused.
		std::vector<Math::Vector3> packed;          // Their particle positions packed.
		std::vector<Math::Vector3> packedPrevious;  // Their positions at the start of the last substep: which side they came from.

		Math::Bounds bounds = Math::Bounds::Zero(); // Broad phase bounds.
		bool accelStale = true;                     // Is the internal acceleration structure old? If yes it needs to be updated, before queries.

		// Leaf i is packed point i: its swept path over the step, grown by the shape's radius.
		Collections::BoundingVolumeHierarchy pointTree;
		float pointTreeBuiltCost = 0.0f;            // The tree's cost right after its last build

		static constexpr float kPointTreeRebuildRatio = 1.5f;   // Rebuild when quality is 50% worse than right after a build.

		// Where each point is predicted to go this step. Valid after ComputeMotion.
		std::vector<Math::Vector3> pointDisplacement;
		std::vector<float> pointMotion;             // How far each point may move: its displacement plus the slack.
		float maxPointMotion = 0.0f;

		static constexpr float kMotionSlack = 0.25f;   // Extra allowance, as a share of each point's predicted motion.

		// Fills pointOfParticle from vertices. Call after vertices changes.
		void BuildPointOfParticle(uint32_t bodyParticleCount)
		{
			pointOfParticle.assign(bodyParticleCount, UINT32_MAX);
			for (uint32_t v = 0; v < (uint32_t)vertices.size(); v++)
				pointOfParticle[vertices[v]] = v;
		}

		// The shape's point of a softbody particle, or UINT32_MAX if the shape doesn't use it.
		uint32_t PointOfParticle(uint32_t particle) const
		{
			return particle < pointOfParticle.size() ? pointOfParticle[particle] : UINT32_MAX;
		}

		void Pack(const SoftbodyView& view)
		{
			packed.resize(vertices.size());
			for (size_t i = 0; i < vertices.size(); i++)
				packed[i] = view.positions[vertices[i]];
		}

		void PackPrevious(const SoftbodyView& view)
		{
			packedPrevious.resize(vertices.size());
			for (size_t i = 0; i < vertices.size(); i++)
				packedPrevious[i] = view.prevPositions[vertices[i]];
		}

		// Call after Pack: predicts each point's motion over the step.
		void ComputeMotion(const SoftbodyView& view, float dt, const Math::Vector3& gravity)
		{
			const size_t count = packed.size();
			pointDisplacement.resize(count);
			pointMotion.resize(count);
			maxPointMotion = 0.0f;

			for (size_t i = 0; i < count; i++)
			{
				pointDisplacement[i] = dt * view.velocities[vertices[i]] + (dt * dt) * gravity;
				pointMotion[i] = pointDisplacement[i].Length() * (1.0f + kMotionSlack);
				maxPointMotion = std::max(maxPointMotion, pointMotion[i]);
			}
		}

		// Where a point may be during the step, without its radius.
		Math::Bounds SweptPathBounds(uint32_t point) const
		{
			const Math::Vector3& p = packed[point];

			Math::Bounds path(p, Math::Vector3::Zero());
			path.Encapsulate(p + pointDisplacement[point]);

			const float slack = pointMotion[point] * kMotionSlack / (1.0f + kMotionSlack);
			path.min -= slack;
			path.max += slack;
			return path;
		}

		// Call after ComputeMotion: refits the point tree or rebuilds it when quality dropped.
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
					const Math::Bounds path = SweptPathBounds((uint32_t)point);
					min = path.min;
					max = path.max;
					min -= radius;
					max += radius;
				});

			if (pointTree.ComputeCost() > kPointTreeRebuildRatio * pointTreeBuiltCost)
				BuildPointTree();
		}

		// Calls f(point) for every point whose swept leaf overlaps the bounds. f may return false to stop.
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
			pointTree.Build((int)packed.size(), [&](int point)
				{
					Math::Bounds leaf = SweptPathBounds((uint32_t)point);
					leaf.min -= radius;
					leaf.max += radius;
					return Simd::Bounds4::FromBounds(leaf);
				});
			pointTreeBuiltCost = pointTree.ComputeCost();
		}
	};
}