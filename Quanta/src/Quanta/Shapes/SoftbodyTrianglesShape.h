#pragma once

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/Shapes/SoftbodyTrianglesShapeDescription.h>
#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collections/UniformSpatialHashGrid.h>
#include <Quanta/Utilities/SoftbodyUtilities.h>

#include <algorithm>
#include <cassert>
#include <cmath>

namespace Quanta
{
	// A thin surface over a softbody's particles: triangles (the body's surface, or a given set) with a thickness.
	// Its corners are points too: they make the vertex contacts with rigid shapes, and meet other bodies' spheres.
	struct SoftbodyTrianglesShape
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyTriangles;

		static constexpr bool kDynamic = true;
		static constexpr bool kHasPoints = true;
		static constexpr bool kHasSegments = false;
		static constexpr bool kHasTriangles = true;

		DynamicShapeCore core;

	private:
		float requestedRadius = -1.0f;
		std::vector<uint32_t> requestedTriangles;   // The description's, in body particles. Empty: the surface

		std::vector<uint32_t> triangles;            // 3 per triangle: indices into core.vertices / core.packed
		float averageEdge = 0.0f;

		Collections::UniformSpatialHashGrid hashGrid;

		void BuildPrimitives(const SoftbodyView& view, uint32_t topologyVersion)
		{
			std::vector<uint32_t> bodyTriangles = requestedTriangles;
			if (bodyTriangles.empty())
				Utilities::ComputeSurfaceTriangles(view, bodyTriangles);

			// The particles the triangles use, and each one's place among them.
			core.vertices.clear();
			Utilities::ComputeTriangleParticles(bodyTriangles, view.positions.size, core.vertices);

			std::vector<uint32_t> vertexOf(view.positions.size, UINT32_MAX);
			for (uint32_t v = 0; v < (uint32_t)core.vertices.size(); v++)
				vertexOf[core.vertices[v]] = v;

			triangles.resize(bodyTriangles.size());
			for (size_t i = 0; i < bodyTriangles.size(); i++)
			{
				assert(bodyTriangles[i] < view.positions.size && "Triangle corner out of range");
				triangles[i] = vertexOf[bodyTriangles[i]];
			}

			averageEdge = Utilities::ComputeAverageEdgeLength(view, bodyTriangles);
			core.radius = requestedRadius < 0.0f ? 0.05f * averageEdge : requestedRadius; // TODO: Adjust percentage of edge length based on if the bodies pass through each other.

			core.attachedVersion = topologyVersion;
			core.Pack(view);
			core.ComputeBounds(view, 0.0f);
			core.accelStale = true;
		}

	public:
		SoftbodyTrianglesShape() = default;

		SoftbodyTrianglesShape(const SoftbodyTrianglesShapeDescription& desc)
			: requestedRadius(desc.contactRadius), requestedTriangles(desc.triangles)
		{
			core.body = desc.body;
			core.selfCollision = desc.selfCollision;
		}

		SoftbodyTrianglesShapeDescription ToDescription() const
		{
			return SoftbodyTrianglesShapeDescription(core.body, requestedTriangles, requestedRadius, core.selfCollision);
		}

		// ------ Lifecycle (called by the engine, one task per shape) ------

		// Once, when its collider is added: its triangles and particles, and their positions.
		void OnAttach(const SoftbodyView& view, ColliderHandle collider, uint32_t topologyVersion)
		{
			assert(!core.collider.IsValid() && "A dynamic shape belongs to one collider");

			core.collider = collider;
			BuildPrimitives(view, topologyVersion);
		}

		// When its collider is removed: frees the per-body data. The shape can then be attached again.
		void OnDetach()
		{
			core.collider = ColliderHandle();
			core.vertices.clear();  core.vertices.shrink_to_fit();
			core.packed.clear();    core.packed.shrink_to_fit();
			triangles.clear();      triangles.shrink_to_fit();
			core.bounds = Math::Bounds::Zero();
			core.accelStale = true;
		}

		// After the body's particles or tets changed: the surface is extracted again (given triangles are kept as they are).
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

		// Each substep it's queried in: positions, and the hash of the corners.
		// Other shapes query the corners with their triangles, about an edge large: cells of that size keep those queries to a few cells.
		void Prepare(const SoftbodyView& view, float margin)
		{
			core.Pack(view);
			const float cellSize = std::max(2.0f * core.radius + margin, averageEdge + 2.0f * (core.radius + margin));
			hashGrid.Build(core.packed.data(), (uint32_t)core.packed.size(), cellSize);
			core.accelStale = false;
		}

		// ------ Data for the kernels ------

		const Math::Bounds& GetBounds() const { return core.bounds; }
		float GetRadius() const { return core.radius; }

		// Points: the triangles' corners.
		uint32_t PointCount() const { return (uint32_t)core.packed.size(); }
		const Math::Vector3& PointPosition(uint32_t point) const { return core.packed[point]; }
		uint32_t PointParticle(uint32_t point) const { return core.vertices[point]; }   // The body's particle index

		// Corners that may touch the bounds (not grown by the radius: the caller adds it). f may return false to stop.
		template <typename F>
		void QueryPoints(const Math::Bounds& bounds, F&& f) const
		{
			assert(!core.accelStale && "Prepare the shape before querying it");
			hashGrid.Query(bounds, std::forward<F>(f));
		}

		// Corners that may touch the bounds: from the hash when it's current, otherwise all of them. f returns false to stop.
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

		// Triangles.
		uint32_t TriangleCount() const { return (uint32_t)(triangles.size() / 3); }

		// A triangle's corners, as points (PointPosition / PointParticle).
		void TriangleCorners(uint32_t triangle, uint32_t& v0, uint32_t& v1, uint32_t& v2) const
		{
			v0 = triangles[3 * triangle];
			v1 = triangles[3 * triangle + 1];
			v2 = triangles[3 * triangle + 2];
		}

		// Triangles whose bounds overlap the given bounds (not grown by the thickness: the caller adds it). f returns false to stop.
		// The packed positions are current after Refresh or Prepare, so this works at any time. A scan for now: the refit BVH goes here.
		template <typename F>
		void QueryTriangles(const Math::Bounds& bounds, F&& f) const
		{
			for (uint32_t t = 0; t < TriangleCount(); t++)
			{
				const Math::Vector3& a = core.packed[triangles[3 * t]];
				const Math::Vector3& b = core.packed[triangles[3 * t + 1]];
				const Math::Vector3& c = core.packed[triangles[3 * t + 2]];

				Math::Bounds triangleBounds(a, Math::Vector3::Zero());
				triangleBounds.Encapsulate(b);
				triangleBounds.Encapsulate(c);

				if (triangleBounds.Overlaps(bounds) && !f(t))
					return;
			}
		}

		// ------ Shape interface ------

		// Just for uniformity with rigid shapes.
		Math::Vector3 ComputeUnitInertiaTensor() const { return Math::Vector3::Zero(); }
		float ComputeVolume() const { return 0.0f; }

		// The nearest triangle the ray hits (Möller-Trumbore, two-sided: rays may hit the surface from inside a cavity too).
		// worldPose is not used: the packed positions are in world space. The hit's index is the triangle's, in this shape.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			float best = r.distance;
			bool found = false;

			for (uint32_t t = 0; t < TriangleCount(); t++)
			{
				const Vector3& a = core.packed[triangles[3 * t]];
				const Vector3& b = core.packed[triangles[3 * t + 1]];
				const Vector3& c = core.packed[triangles[3 * t + 2]];

				const Vector3 e1 = b - a;
				const Vector3 e2 = c - a;

				const Vector3 p = Vector3::Cross(r.direction, e2);
				const float det = Vector3::Dot(e1, p);
				if (std::abs(det) < 1e-12f)
					continue;   // The ray runs along the triangle's plane

				const float invDet = 1.0f / det;
				const Vector3 s = r.origin - a;

				const float u = Vector3::Dot(s, p) * invDet;
				if (u < 0.0f || u > 1.0f)
					continue;

				const Vector3 q = Vector3::Cross(s, e1);
				const float v = Vector3::Dot(r.direction, q) * invDet;
				if (v < 0.0f || u + v > 1.0f)
					continue;

				const float dist = Vector3::Dot(e2, q) * invDet;
				if (dist < 0.0f || dist > best)
					continue;

				best = dist;
				found = true;

				// The geometric normal points outwards; flipped to face the ray.
				Vector3 n = Vector3::Cross(e1, e2).Normalized();
				if (Vector3::Dot(n, r.direction) > 0.0f)
					n = -1.0f * n;

				outHit.distance = dist;
				outHit.worldPosition = r.origin + dist * r.direction;
				outHit.worldNormal = n;
				outHit.index = (int)t;
				outHit.barycentric = Vector3(1.0f - u - v, u, v);   // Weights of the corners at the hit point
			}

			return found;
		}
	};
}