#pragma once

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Shapes/SoftbodyTrianglesShapeDescription.h>
#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Utilities/SoftbodyUtilities.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Collisions/Distance/ShapeProxy.h>

#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Simd/Float4.h>
#include <Quanta/Simd/Bounds4.h>

#include <algorithm>
#include <array>
#include <set>
#include <Quanta/Diagnostics/Assert.h>
#include <cmath>

namespace Quanta
{
	// A thin surface over a softbody's particles: triangles (the body's surface, or a given set) with a thickness.
	// Its corners are points too: they make the vertex contacts with rigid shapes, and meet other bodies' spheres.
	struct SoftbodyTrianglesShape
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyTriangles;
		static constexpr ShapeCategory Category = ShapeCategory::Dynamic;

		static constexpr bool kDynamic = true;
		static constexpr bool kHasPoints = true;
		static constexpr bool kHasSegments = false;
		static constexpr bool kHasTriangles = true;

		DynamicShapeCore core;

	private:
		float requestedRadius = 0.0f;
		std::vector<uint32_t> requestedTriangles;   // The description's, in body particles. Empty: the surface

		bool doubleSided = false;                      // Whether the shape should collide from both sides of the triangle

		std::vector<uint32_t> triangles;            // 3 per triangle: indices into core.vertices / core.packed

		// Leaf i is triangle i: its exact bounds after Refresh, its swept bounds after Prepare.
		Collections::BoundingVolumeHierarchy tree;
		float builtCost = 0.0f;                     // The tree's cost right after its last build

		static constexpr float kRebuildCostRatio = 1.5f; // Tree rebuild when quality is 50% worse than the initial quality.

		Simd::Bounds4 TriangleBounds(uint32_t t) const
		{
			using namespace Simd;

			const Float4 a = Load(core.packed[triangles[3 * t]]);
			const Float4 b = Load(core.packed[triangles[3 * t + 1]]);
			const Float4 c = Load(core.packed[triangles[3 * t + 2]]);

			return Bounds4::FromMinMax(Min(Min(a, b), c), Max(Max(a, b), c));
		}

		void BuildTree()
		{
			tree.Build((int)TriangleCount(), [this](int t) { return TriangleBounds((uint32_t)t); });
			builtCost = tree.ComputeCost();
		}

		void RefitTree()
		{
			tree.Refit([this](int t, Math::Vector3& min, Math::Vector3& max)
				{
					const Simd::Bounds4 bounds = TriangleBounds((uint32_t)t);
					min = Simd::ToVector3(bounds.min);
					max = Simd::ToVector3(bounds.max);
				});
		}

		// A triangle's swept corners over the step.
		Math::Bounds SweptTriangleBounds(uint32_t t) const
		{
			Math::Bounds bounds = core.SweptPathBounds(triangles[3 * t]);
			const Math::Bounds b = core.SweptPathBounds(triangles[3 * t + 1]);
			const Math::Bounds c = core.SweptPathBounds(triangles[3 * t + 2]);

			bounds.Encapsulate(b.min);
			bounds.Encapsulate(b.max);
			bounds.Encapsulate(c.min);
			bounds.Encapsulate(c.max);
			return bounds;
		}

		void RefitSweptTree()
		{
			tree.Refit([this](int t, Math::Vector3& min, Math::Vector3& max)
				{
					const Math::Bounds bounds = SweptTriangleBounds((uint32_t)t);
					min = bounds.min;
					max = bounds.max;
				});

			if (tree.ComputeCost() > kRebuildCostRatio * builtCost)
			{
				tree.Build((int)TriangleCount(), [this](int t) { return Simd::Bounds4::FromBounds(SweptTriangleBounds((uint32_t)t)); });
				builtCost = tree.ComputeCost();
			}
		}

		// The description's triangles, or the body's surface.
		std::vector<uint32_t> ResolvedTriangles(const SoftbodyView& view) const
		{
			if (!requestedTriangles.empty())
				return requestedTriangles;

			std::vector<uint32_t> surface;
			Utilities::ComputeSurfaceTriangles(view, surface);
			return surface;
		}

		// After an edit. Not attached yet: OnAttach builds from the new request.
		void Rebuild(const SoftbodyView& view)
		{
			if (core.collider.IsValid())
				BuildPrimitives(view, core.attachedVersion);
		}

		// The same for any order of the corners.
		static std::array<uint32_t, 3> TriangleKey(uint32_t a, uint32_t b, uint32_t c)
		{
			std::array<uint32_t, 3> key = { a, b, c };
			std::sort(key.begin(), key.end());
			return key;
		}

		void BuildPrimitives(const SoftbodyView& view, uint32_t topologyVersion)
		{
			const std::vector<uint32_t> bodyTriangles = ResolvedTriangles(view);

			// The particles the triangles use, and each one's place among them.
			core.vertices.clear();
			Utilities::ComputeTriangleParticles(bodyTriangles, view.positions.Size(), core.vertices);

			core.BuildPointOfParticle(view.positions.Size());
			const std::vector<uint32_t>& vertexOf = core.pointOfParticle;

			triangles.resize(bodyTriangles.size());
			for (size_t i = 0; i < bodyTriangles.size(); i++)
			{
				QT_ASSERT(bodyTriangles[i] < view.positions.Size(), "Triangle corner out of range");
				triangles[i] = vertexOf[bodyTriangles[i]];
			}

			core.radius = requestedRadius;

			core.attachedVersion = topologyVersion;
			core.Pack(view);
			core.ComputeBounds(view, 0.0f);
			BuildTree();
			core.accelStale = true;
		}

	public:
		SoftbodyTrianglesShape() = default;

		SoftbodyTrianglesShape(const SoftbodyTrianglesShapeDescription& desc)
			: requestedRadius(desc.contactRadius), requestedTriangles(desc.triangles), doubleSided(desc.doubleSided)
		{
			core.body = desc.body;
			core.selfCollision = desc.selfCollision;
		}

		SoftbodyTrianglesShapeDescription ToDescription() const
		{
			return SoftbodyTrianglesShapeDescription(core.body, requestedTriangles, requestedRadius, core.selfCollision, doubleSided);
		}

		// ------ Editing (through SoftbodyTrianglesShapeRef) ------
		// The first edit turns the default (the surface) into a list: it's no longer extracted again when the topology changes.

		// Adds triangles, 3 body particles each wound outwards, skipping ones already in the shape. Returns how many were added.
		uint32_t AddTriangles(Collections::Span<uint32_t> particleTriples, const SoftbodyView& view)
		{
			QT_ASSERT(particleTriples.Size() % 3 == 0, "Triangles need 3 particle indices each");

			std::vector<uint32_t> current = ResolvedTriangles(view);
			std::set<std::array<uint32_t, 3>> existing;
			for (size_t i = 0; i + 2 < current.size(); i += 3)
				existing.insert(TriangleKey(current[i], current[i + 1], current[i + 2]));

			const uint32_t particleCount = (uint32_t)view.positions.Size();
			uint32_t added = 0;
			for (int i = 0; i + 2 < particleTriples.Size(); i += 3)
			{
				const uint32_t a = particleTriples[i], b = particleTriples[i + 1], c = particleTriples[i + 2];
				const bool valid = a < particleCount && b < particleCount && c < particleCount && a != b && b != c && a != c;
				QT_ASSERT(valid, "A triangle needs 3 different particles of the body");
				if (!valid || !existing.insert(TriangleKey(a, b, c)).second)
					continue;

				current.insert(current.end(), { a, b, c });
				added++;
			}

			if (added > 0)
			{
				requestedTriangles = std::move(current);
				Rebuild(view);
			}
			return added;
		}

		// Removes triangles by their index in the shape. Returns how many were removed. Never removes them all: remove the collider instead.
		uint32_t RemoveTriangles(Collections::Span<uint32_t> triangleIndices, const SoftbodyView& view)
		{
			const std::vector<uint32_t> current = ResolvedTriangles(view);
			const uint32_t count = (uint32_t)(current.size() / 3);

			std::vector<uint8_t> removed(count, 0);
			for (const uint32_t t : triangleIndices)
			{
				QT_ASSERT(t < count, "Triangle index out of range");
				if (t < count)
					removed[t] = 1;
			}

			std::vector<uint32_t> kept;
			kept.reserve(current.size());
			for (uint32_t t = 0; t < count; t++)
			{
				if (!removed[t])
					kept.insert(kept.end(), { current[3 * t], current[3 * t + 1], current[3 * t + 2] });
			}

			const uint32_t removedCount = count - (uint32_t)(kept.size() / 3);
			QT_ASSERT(removedCount == 0 || !kept.empty(), "Removing every triangle of a shape: remove its collider instead");
			if (removedCount == 0 || kept.empty())
				return 0;

			requestedTriangles = std::move(kept);
			Rebuild(view);
			return removedCount;
		}

		// ------ Lifecycle (called by the engine, one task per shape) ------

		// Once, when its collider is added: its triangles and particles, and their positions.
		void OnAttach(const SoftbodyView& view, ColliderHandle collider, uint32_t topologyVersion)
		{
			QT_ASSERT(!core.collider.IsValid(), "A dynamic shape belongs to one collider");

			core.collider = collider;
			BuildPrimitives(view, topologyVersion);
		}

		// When its collider is removed: frees the per-body data. The shape can then be attached again.
		void OnDetach()
		{
			core.collider = ColliderHandle();
			core.vertices.clear();  core.vertices.shrink_to_fit();
			core.pointOfParticle.clear();  core.pointOfParticle.shrink_to_fit();
			core.packed.clear();    core.packed.shrink_to_fit();
			core.packedPrevious.clear();  core.packedPrevious.shrink_to_fit();
			triangles.clear();      triangles.shrink_to_fit();
			tree.Clear();
			core.pointTree.Clear();
			core.bounds = Math::Bounds::Zero();
			core.accelStale = true;
		}

		// After the body's particles or tets changed: the surface is extracted again (given triangles are kept as they are).
		void OnTopologyChanged(const SoftbodyView& view, uint32_t topologyVersion)
		{
			BuildPrimitives(view, topologyVersion);
		}

		// End of every step: positions, the tree, and broad-phase bounds (covering the next step's motion).
		void Refresh(const SoftbodyView& view, float dt)
		{
			core.Pack(view);
			core.ComputeBounds(view, dt);
			core.accelStale = true;

			RefitTree();
			if (tree.ComputeCost() > kRebuildCostRatio * builtCost)
				BuildTree();
		}

		// Once per step, before being queried: both trees cover where the primitives may go during the step.
		void Prepare(const SoftbodyView& view, float dt, const Math::Vector3& gravity)
		{
			core.Pack(view);
			core.PackPrevious(view);
			core.ComputeMotion(view, dt, gravity);
			RefitSweptTree();
			core.UpdatePointTree();
			core.accelStale = false;
		}

		// ------ Data for the kernels ------

		const Math::Bounds& GetBounds() const { return core.bounds; }
		float GetRadius() const { return core.radius; }

		// Takes effect at once: the bounds follow it.
		void SetRadius(float radius, const SoftbodyView& view)
		{
			requestedRadius = radius;
			core.radius = radius;

			if (core.collider.IsValid())
				core.ComputeBounds(view, 0.0f);
		}

		bool IsDoubleSided() const { return doubleSided; }
		void SetDoubleSided(bool value) { doubleSided = value; }

		// Points: the triangles' corners.
		uint32_t PointCount() const { return (uint32_t)core.packed.size(); }
		const Math::Vector3& PointPosition(uint32_t point) const { return core.packed[point]; }
		// Where the point was at the start of the last substep. Valid after Prepare.
		const Math::Vector3& PointPreviousPosition(uint32_t point) const { return core.packedPrevious[point]; }
		uint32_t PointSoftbodyParticle(uint32_t point) const { return core.vertices[point]; }   // The softbody particle index of a shape particle (point)

		// How far a point may move this step, and where it may be without its radius. Valid after Prepare.
		float PointMotion(uint32_t point) const { return core.pointMotion[point]; }
		float GetMaxPointMotion() const { return core.maxPointMotion; }
		const Math::Vector3& PointDisplacement(uint32_t point) const { return core.pointDisplacement[point]; }
		Math::Bounds SweptPathBounds(uint32_t point) const { return core.SweptPathBounds(point); }

		// Corners whose swept leaf overlaps the bounds: the caller doesn't add this shape's radius. f may return false to stop.
		template <typename F>
		void QueryPoints(const Math::Bounds& bounds, F&& f) const
		{
			QT_ASSERT(!core.accelStale, "Prepare the shape before querying it");
			core.QueryPointTree(bounds, std::forward<F>(f));
		}

		// Corners that may touch the bounds: from the tree when it's current, otherwise all of them. f returns false to stop.
		template <typename F>
		void ForEachCandidatePoint(const Math::Bounds& bounds, F&& f) const
		{
			if (!core.accelStale)
			{
				core.QueryPointTree(bounds, std::forward<F>(f));
				return;
			}

			for (uint32_t i = 0; i < (uint32_t)core.packed.size(); i++)
				if (!f(i))
					return;
		}

		// Triangles.
		uint32_t TriangleCount() const { return (uint32_t)(triangles.size() / 3); }

		// A triangle's corners, as points (PointPosition / PointSoftbodyParticle).
		void TriangleCorners(uint32_t triangle, uint32_t& v0, uint32_t& v1, uint32_t& v2) const
		{
			v0 = triangles[3 * triangle];
			v1 = triangles[3 * triangle + 1];
			v2 = triangles[3 * triangle + 2];
		}

		// Triangles whose bounds overlap the given bounds (not grown by the thickness: the caller adds it). f returns false to stop.
		// Current after Refresh or Prepare.
		template <typename F>
		void QueryTriangles(const Math::Bounds& bounds, F&& f) const
		{
			tree.Query(Simd::Bounds4::FromBounds(bounds), [&](int t) { return f((uint32_t)t); });
		}

		// ------ Shape interface ------

		// Just for uniformity with rigid shapes.
		Math::Vector3 ComputeUnitInertiaTensor() const { return Math::Vector3::Zero(); }
		float ComputeVolume() const { return 0.0f; }

		// Calls f(triangle, maxT) for every triangle the box may touch while moving along a unit direction for maxT. f may lower maxT.
		template <typename F>
		void SweepElements(const Math::Bounds& box, const Math::Vector3& direction, float maxT, F&& f) const
		{
			const Math::Vector3 r(core.radius, core.radius, core.radius);
			tree.SweepBox(Math::Bounds::FromMinMax(box.min - r, box.max + r), direction, maxT, [&](int leaf, float& t) { f((uint32_t)leaf, t); });
		}

		// A triangle as a shape cast proxy
		ShapeProxy ElementProxy(uint32_t triangle) const
		{
			const Math::Vector3 corners[3] = { core.packed[triangles[3 * triangle]], core.packed[triangles[3 * triangle + 1]], core.packed[triangles[3 * triangle + 2]] };
			return ShapeProxy::FromInline(corners, 3, core.radius);
		}

		// A shape cast's hit on a triangle: its index in this shape, and its corners' weights at the point nearest to 'point'.
		void ElementHit(uint32_t triangle, const Math::Vector3& point, int& outIndex, Math::Vector3& outBarycentric) const
		{
			const Math::Vector3& a = core.packed[triangles[3 * triangle]];
			const Math::Vector3& b = core.packed[triangles[3 * triangle + 1]];
			const Math::Vector3& c = core.packed[triangles[3 * triangle + 2]];

			Math::ClosestPointOnTriangle(point, a, b, c, outBarycentric);
			outIndex = (int)triangle;
		}

		// The body's particle indices of a triangle's corners.
		void TriangleSoftbodyParticles(uint32_t triangle, uint32_t& p0, uint32_t& p1, uint32_t& p2) const
		{
			p0 = core.vertices[triangles[3 * triangle]];
			p1 = core.vertices[triangles[3 * triangle + 1]];
			p2 = core.vertices[triangles[3 * triangle + 2]];
		}

		// The nearest triangle the ray hits (Möller-Trumbore, two-sided: rays may hit the surface from inside a cavity too).
		// worldPose is not used: the packed positions are in world space. The hit's index is the triangle's, in this shape.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			bool found = false;

			tree.Raycast(r.origin, r.direction, r.distance, [&](int leaf, float& maxT)
				{
					const uint32_t t = (uint32_t)leaf;
					const Vector3& a = core.packed[triangles[3 * t]];
					const Vector3& b = core.packed[triangles[3 * t + 1]];
					const Vector3& c = core.packed[triangles[3 * t + 2]];

					const Vector3 e1 = b - a;
					const Vector3 e2 = c - a;

					const Vector3 p = Vector3::Cross(r.direction, e2);
					const float det = Vector3::Dot(e1, p);
					if (std::abs(det) < 1e-12f)
						return;   // The ray runs along the triangle's plane

					const float invDet = 1.0f / det;
					const Vector3 s = r.origin - a;

					const float u = Vector3::Dot(s, p) * invDet;
					if (u < 0.0f || u > 1.0f)
						return;

					const Vector3 q = Vector3::Cross(s, e1);
					const float v = Vector3::Dot(r.direction, q) * invDet;
					if (v < 0.0f || u + v > 1.0f)
						return;

					const float dist = Vector3::Dot(e2, q) * invDet;
					if (dist < 0.0f || dist > maxT)
						return;

					// Nearer hits only from here on.
					maxT = dist;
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
				});

			return found;
		}
	};
}