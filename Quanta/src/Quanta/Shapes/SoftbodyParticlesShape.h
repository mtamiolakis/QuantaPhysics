#pragma once

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/Shapes/SoftbodyParticlesShapeDescription.h>
#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collections/UniformSpatialHashGrid.h>
#include <Quanta/Utilities/SoftbodyUtilities.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>

#include <algorithm>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>
#include <limits>

namespace Quanta
{
	struct SoftbodyParticlesShape
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyParticles;
		static constexpr ShapeCategory Category = ShapeCategory::Dynamic;

		static constexpr bool kDynamic = true;
		static constexpr bool kHasPoints = true;
		static constexpr bool kHasSegments = false;
		static constexpr bool kHasTriangles = false;

		DynamicShapeCore core;

	private:
		float requestedRadius = -1.0f;
		std::vector<uint32_t> requestedParticles; // The description's particles. Empty: the surface
		float averageEdge = 0.0f;

		Collections::UniformSpatialHashGrid hashGrid;

		void BuildPrimitives(const SoftbodyView& view, uint32_t topologyVersion)
		{
			std::vector<uint32_t> surfaceTriangles;
			Utilities::ComputeSurfaceTriangles(view, surfaceTriangles);
			
			std::vector<uint32_t> bodyParticles = requestedParticles;

			// If not set use all particles
			core.vertices.clear();
			if (bodyParticles.empty())
			{
				core.vertices.reserve(view.positions.size);
				for (uint32_t i = 0; i < view.positions.size; i++)
				{
					core.vertices.push_back(i);
				}
			}
			else
			{
				core.vertices = bodyParticles;
			}

			averageEdge = Utilities::ComputeAverageEdgeLength(view, surfaceTriangles);
			core.radius = requestedRadius < 0.0f ? 0.6f * averageEdge : requestedRadius; // 0.6f to have some overlap between particles
			core.attachedVersion = topologyVersion;
			core.Pack(view);
			core.ComputeBounds(view, 0.0f);
			core.accelStale = true;
		}

	public:
		SoftbodyParticlesShape() = default;

		SoftbodyParticlesShape(const SoftbodyParticlesShapeDescription& desc)
			: requestedRadius(desc.particleRadius), requestedParticles(desc.particles)

		{
			core.body = desc.body;
			core.selfCollision = desc.selfCollision;
		}

		SoftbodyParticlesShapeDescription ToDescription() const
		{
			return SoftbodyParticlesShapeDescription(core.body, requestedParticles, requestedRadius, core.selfCollision);
		}

		// Called once, from the engine, when the shape's collider is added.
		void OnAttach(const SoftbodyView& view, ColliderHandle collider, uint32_t topologyVersion)
		{
			QT_ASSERT(!core.collider.IsValid(), "A dynamic shape belongs to one collider");

			core.collider = collider;
			BuildPrimitives(view, topologyVersion);

			if (core.radius <= 0.0f)
				QT_LOG_WARNING("Particles shape of softbody %d: the automatic radius is 0 because the body has no surface triangles, so its particles collide with nothing. Set particleRadius",
					(int)core.body);
		}

		// When its collider is removed: frees the per-body data. The shape can then be attached again.
		void OnDetach()
		{
			core.collider = ColliderHandle();
			core.vertices.clear();      core.vertices.shrink_to_fit();
			core.packed.clear();        core.packed.shrink_to_fit();
			core.packedPrevious.clear();  core.packedPrevious.shrink_to_fit();
			core.bounds = Math::Bounds::Zero();
			core.accelStale = true;
		}

		// After the body's particles or tets changed. The subset is kept as given: remap it before, if indices moved.
		void OnTopologyChanged(const SoftbodyView& view, uint32_t topologyVersion)
		{
			BuildPrimitives(view, topologyVersion);
		}

		// End of every step: positions and broad-phase bounds (covering the next step's motion).
		void Refresh(const SoftbodyView& view, float dt)
		{
			core.Pack(view);
			core.ComputeBounds(view, dt);
			core.accelStale = true;
		}

		// Each substep it's queried in (and before parallel queries): positions and the hash.
		// 'margin': how far beyond touching the queries look.
		void Prepare(const SoftbodyView& view, float margin)
		{
			core.Pack(view);
			core.PackPrevious(view);
			hashGrid.Build(core.packed.data(), (uint32_t)core.packed.size(), 2.0f * core.radius + margin);
			core.accelStale = false;
		}
		
		// ------ Data for the kernels ------

		const Math::Bounds& GetBounds() const { return core.bounds; }
		float GetRadius() const { return core.radius; }
		uint32_t PointCount() const { return (uint32_t)core.packed.size(); }
		const Math::Vector3& PointPosition(uint32_t point) const { return core.packed[point]; }
		// Where the point was at the start of the substep. Valid after Prepare.
		const Math::Vector3& PointPreviousPosition(uint32_t point) const { return core.packedPrevious[point]; }
		// The most any point moved this substep. Valid after Prepare.
		float GetMaxDisplacement() const { return core.maxDisplacement; }
		uint32_t PointParticle(uint32_t point) const { return core.vertices[point]; }   // The body's particle index

		// Points whose sphere may touch the bounds (not grown by the radius: the caller adds it). f may return false to stop.
		template <typename F>
		void QueryPoints(const Math::Bounds& bounds, F&& f) const
		{
			QT_ASSERT(!core.accelStale, "Prepare the shape before querying it");
			hashGrid.Query(bounds, std::forward<F>(f));
		}

		// Points that may touch the bounds: from the hash when it's current, otherwise all of them.
		// f should return false to stop.
		template <typename F>
		void ForEachCandidatePoint(const Math::Bounds& bounds, F&& f) const
		{
			if (!core.accelStale)
			{
				hashGrid.Query(bounds, std::forward<F>(f));
				return;
			}

			for (uint32_t i = 0; i < (uint32_t)core.packed.size(); i++)
				if (!f(i))
					return;
		}

		// ------ Shape interface ------

		// Just for uniformity with rigid shapes.
		Math::Vector3 ComputeUnitInertiaTensor() const { return Math::Vector3::Zero(); }
		float ComputeVolume() const { return 0.0f; }

		// The nearest particle the ray hits, each a sphere of 'particleRadius'. For this shape, worldPose is not used:
		// the packed positions are already in world space. Rays starting inside a particle don't hit it.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using namespace Quanta::Math;

			if (core.packed.empty())
				return false;

			float best = r.distance;   // Shortened at every hit, so only nearer ones count
			bool found = false;

			// One particle as a sphere (from Ericson, 5.3.2).
			auto testParticle = [&](uint32_t i)
				{
					const Vector3& center = core.packed[i];
					const Vector3 m = r.origin - center;
					const float b = Vector3::Dot(m, r.direction);
					const float c = m.LengthSqr() - core.radius * core.radius;

					// Starting inside (c <= 0), or outside and pointing away (b > 0): no hit on this one.
					if (c <= 0.0f || b > 0.0f)
						return;

					const float discr = b * b - c;
					if (discr < 0.0f)
						return;

					const float t = -b - std::sqrt(discr);
					if (t > best)
						return;

					best = t;
					found = true;

					outHit.distance = t;
					outHit.worldPosition = r.origin + t * r.direction;
					outHit.worldNormal = (outHit.worldPosition - center) * (1.0f / core.radius);
					outHit.index = (int)core.vertices[i];
				};

			// Few particles, or a hash older than the positions (between steps, or never prepared): scan them all.
			constexpr size_t kMinParticlesForGrid = 256;
			if (core.accelStale || core.packed.size() < kMinParticlesForGrid)
			{
				for (uint32_t i = 0; i < (uint32_t)core.packed.size(); i++)
					testParticle(i);
				return found;
			}

			// The part of the ray inside the bounds, grown by the radius: the particles' spheres are all inside.
			Bounds grown = core.bounds;
			grown.min -= core.radius;
			grown.max += core.radius;

			float tEnter = 0.0f;
			float tExit = r.distance;
			for (int axis = 0; axis < 3; axis++)
			{
				const float o = r.origin[axis], d = r.direction[axis];
				if (std::abs(d) < 1e-12f)
				{
					if (o < grown.min[axis] || o > grown.max[axis])
						return false;   // Parallel to this slab, and outside it
					continue;
				}

				float t0 = (grown.min[axis] - o) / d;
				float t1 = (grown.max[axis] - o) / d;
				if (t0 > t1)
					std::swap(t0, t1);

				tEnter = std::fmax(tEnter, t0);
				tExit = std::fmin(tExit, t1);
				if (tEnter > tExit)
					return false;
			}

			// Walk the cells along the ray, nearest first (from A Fast Voxel Traversal Algorithm, Amanatides & Woo).
			// A sphere sticks out of its cell by up to its radius: with cells at least that large, its centre is in the cell
			// of any point on it, or a neighbour. So each cell tests its neighbours too, and a hit found by now is final
			// once the next cell starts beyond it.
			const float cellSize = hashGrid.GetCellSize();
			QT_ASSERT(cellSize >= core.radius, "The hash cells must be at least the particle radius for the raycast walk");

			int cell[3];
			hashGrid.CellOf(r.origin + tEnter * r.direction, cell[0], cell[1], cell[2]);

			int step[3];
			float tNext[3];    // Where the ray crosses into the next cell, per axis
			float tDelta[3];   // How far along the ray one cell is, per axis
			for (int axis = 0; axis < 3; axis++)
			{
				const float d = r.direction[axis];
				if (std::abs(d) < 1e-12f)
				{
					step[axis] = 0;
					tNext[axis] = std::numeric_limits<float>::infinity();
					tDelta[axis] = std::numeric_limits<float>::infinity();
					continue;
				}

				step[axis] = d > 0.0f ? 1 : -1;
				const float boundary = (float)(cell[axis] + (d > 0.0f ? 1 : 0)) * cellSize;
				tNext[axis] = (boundary - r.origin[axis]) / d;
				tDelta[axis] = cellSize / std::abs(d);
			}

			float tCell = tEnter;   // Where the ray enters the current cell
			while (tCell <= tExit && tCell <= best)
			{
				for (int dz = -1; dz <= 1; dz++)
					for (int dy = -1; dy <= 1; dy++)
						for (int dx = -1; dx <= 1; dx++)
							hashGrid.QueryCell(cell[0] + dx, cell[1] + dy, cell[2] + dz, testParticle);

				// Into the next cell: across whichever face the ray reaches first.
				const int axis = tNext[0] < tNext[1] ? (tNext[0] < tNext[2] ? 0 : 2) : (tNext[1] < tNext[2] ? 1 : 2);
				cell[axis] += step[axis];
				tCell = tNext[axis];
				tNext[axis] += tDelta[axis];
			}

			return found;
		}
	};
}