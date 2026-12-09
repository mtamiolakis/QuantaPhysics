#pragma once

#include <Quanta/Math/Geometry.h>
#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Shapes/SoftbodySegmentsShapeDescription.h>
#include <Quanta/Shapes/RayShapeHit.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Collisions/Distance/ShapeProxy.h>

#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Simd/Float4.h>
#include <Quanta/Simd/Bounds4.h>

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace Quanta
{
	// A shape with softbody segments (capsules between two particles)
	struct SoftbodySegmentsShape
	{
		static constexpr ShapeType Type = ShapeType::SoftbodySegments;
		static constexpr ShapeCategory Category = ShapeCategory::Dynamic;

		static constexpr bool kDynamic = true;
		static constexpr bool kHasPoints = true;
		static constexpr bool kHasSegments = true;
		static constexpr bool kHasTriangles = false;

		DynamicShapeCore core;

	private:
		float requestedRadius = 0.0f;
		std::vector<uint32_t> requestedSegments;   // The description's, in body particles. Empty: consecutive particles

		std::vector<uint32_t> segments;            // 2 per segment: indices into core.vertices / core.packed

		// Leaf i is segment i: its exact bounds after Refresh, its swept bounds after Prepare.
		Collections::BoundingVolumeHierarchy tree;
		float builtCost = 0.0f;                    // The tree's cost right after its last build

		static constexpr float kRebuildCostRatio = 1.5f;   // Tree rebuild when quality is 50% worse than the initial quality.

		Simd::Bounds4 SegmentBounds(uint32_t s) const
		{
			using namespace Simd;

			const Float4 a = Load(core.packed[segments[2 * s]]);
			const Float4 b = Load(core.packed[segments[2 * s + 1]]);

			return Bounds4::FromMinMax(Min(a, b), Max(a, b));
		}

		void BuildTree()
		{
			if (SegmentCount() == 0)
			{
				tree.Clear();
				builtCost = 0.0f;
				return;
			}

			tree.Build((int)SegmentCount(), [this](int s) { return SegmentBounds((uint32_t)s); });
			builtCost = tree.ComputeCost();
		}

		void RefitTree()
		{
			if (SegmentCount() == 0)
				return;

			tree.Refit([this](int s, Math::Vector3& min, Math::Vector3& max)
				{
					const Simd::Bounds4 bounds = SegmentBounds((uint32_t)s);
					min = Simd::ToVector3(bounds.min);
					max = Simd::ToVector3(bounds.max);
				});
		}

		// A segment's swept ends over the step.
		Math::Bounds SweptSegmentBounds(uint32_t s) const
		{
			Math::Bounds bounds = core.SweptPathBounds(segments[2 * s]);
			const Math::Bounds b = core.SweptPathBounds(segments[2 * s + 1]);

			bounds.Encapsulate(b.min);
			bounds.Encapsulate(b.max);
			return bounds;
		}

		void RefitSweptTree()
		{
			if (SegmentCount() == 0)
				return;

			tree.Refit([this](int s, Math::Vector3& min, Math::Vector3& max)
				{
					const Math::Bounds bounds = SweptSegmentBounds((uint32_t)s);
					min = bounds.min;
					max = bounds.max;
				});

			if (tree.ComputeCost() > kRebuildCostRatio * builtCost)
			{
				tree.Build((int)SegmentCount(), [this](int s) { return Simd::Bounds4::FromBounds(SweptSegmentBounds((uint32_t)s)); });
				builtCost = tree.ComputeCost();
			}
		}

		// The description's segments, or consecutive particles.
		std::vector<uint32_t> ResolvedSegments(const SoftbodyView& view) const
		{
			if (!requestedSegments.empty())
				return requestedSegments;

			std::vector<uint32_t> chain;
			for (uint32_t i = 0; i + 1 < (uint32_t)view.positions.Size(); i++)
			{
				chain.push_back(i);
				chain.push_back(i + 1);
			}
			return chain;
		}

		// After an edit. Not attached yet: OnAttach builds from the new request.
		void Rebuild(const SoftbodyView& view)
		{
			if (core.collider.IsValid())
				BuildPrimitives(view, core.attachedVersion);
		}

		static uint64_t SegmentKey(uint32_t a, uint32_t b)
		{
			return a < b ? ((uint64_t)a << 32) | b : ((uint64_t)b << 32) | a;
		}

		void BuildPrimitives(const SoftbodyView& view, uint32_t topologyVersion)
		{
			const std::vector<uint32_t> bodySegments = ResolvedSegments(view);

			QT_ASSERT(bodySegments.size() % 2 == 0, "Segments need 2 particle indices each");

			// The particles the segments use, in the order they're first met, and each one's place among them.
			core.vertices.clear();
			std::vector<uint32_t>& vertexOf = core.pointOfParticle;
			vertexOf.assign(view.positions.Size(), UINT32_MAX);

			segments.resize(bodySegments.size());
			for (size_t i = 0; i < bodySegments.size(); i++)
			{
				const uint32_t particle = bodySegments[i];
				QT_ASSERT(particle < view.positions.Size(), "Segment end out of range");

				if (vertexOf[particle] == UINT32_MAX)
				{
					vertexOf[particle] = (uint32_t)core.vertices.size();
					core.vertices.push_back(particle);
				}

				segments[i] = vertexOf[particle];
			}

			core.radius = requestedRadius;

			core.attachedVersion = topologyVersion;
			core.Pack(view);
			core.ComputeBounds(view, 0.0f);
			BuildTree();
			core.accelStale = true;
		}

	public:
		SoftbodySegmentsShape() = default;

		SoftbodySegmentsShape(const SoftbodySegmentsShapeDescription& desc)
			: requestedRadius(desc.contactRadius), requestedSegments(desc.segments)
		{
			core.body = desc.body;
			core.selfCollision = desc.selfCollision;
		}

		SoftbodySegmentsShapeDescription ToDescription() const
		{
			return SoftbodySegmentsShapeDescription(core.body, requestedSegments, requestedRadius, core.selfCollision);
		}

		// ------ Editing (through SoftbodySegmentsShapeRef) ------
		// The first edit turns the default (consecutive particles) into a list.

		// Adds segments, 2 body particles each, skipping ones already in the shape. Returns how many were added.
		uint32_t AddSegments(Collections::Span<uint32_t> particlePairs, const SoftbodyView& view)
		{
			QT_ASSERT(particlePairs.Size() % 2 == 0, "Segments need 2 particle indices each");

			std::vector<uint32_t> current = ResolvedSegments(view);
			std::unordered_set<uint64_t> existing;
			for (size_t i = 0; i + 1 < current.size(); i += 2)
				existing.insert(SegmentKey(current[i], current[i + 1]));

			uint32_t added = 0;
			for (int i = 0; i + 1 < particlePairs.Size(); i += 2)
			{
				const uint32_t a = particlePairs[i], b = particlePairs[i + 1];
				const bool valid = a < (uint32_t)view.positions.Size() && b < (uint32_t)view.positions.Size() && a != b;
				QT_ASSERT(valid, "A segment needs 2 different particles of the body");
				if (!valid || !existing.insert(SegmentKey(a, b)).second)
					continue;

				current.push_back(a);
				current.push_back(b);
				added++;
			}

			if (added > 0)
			{
				requestedSegments = std::move(current);
				Rebuild(view);
			}
			return added;
		}

		// Removes segments by their index in the shape. Returns how many were removed. Never removes them all: remove the collider instead.
		uint32_t RemoveSegments(Collections::Span<uint32_t> segmentIndices, const SoftbodyView& view)
		{
			const std::vector<uint32_t> current = ResolvedSegments(view);
			const uint32_t count = (uint32_t)(current.size() / 2);

			std::vector<uint8_t> removed(count, 0);
			for (const uint32_t s : segmentIndices)
			{
				QT_ASSERT(s < count, "Segment index out of range");
				if (s < count)
					removed[s] = 1;
			}

			std::vector<uint32_t> kept;
			kept.reserve(current.size());
			for (uint32_t s = 0; s < count; s++)
			{
				if (removed[s])
					continue;

				kept.push_back(current[2 * s]);
				kept.push_back(current[2 * s + 1]);
			}

			const uint32_t removedCount = count - (uint32_t)(kept.size() / 2);
			QT_ASSERT(removedCount == 0 || !kept.empty(), "Removing every segment of a shape: remove its collider instead");
			if (removedCount == 0 || kept.empty())
				return 0;

			requestedSegments = std::move(kept);
			Rebuild(view);
			return removedCount;
		}

		// ------ Lifecycle (called by the engine, one task per shape) ------

		// Once, when its collider is added: its segments and particles, and their positions.
		void OnAttach(const SoftbodyView& view, ColliderHandle collider, uint32_t topologyVersion)
		{
			QT_ASSERT(!core.collider.IsValid(), "A dynamic shape belongs to one collider");

			core.collider = collider;
			BuildPrimitives(view, topologyVersion);

#ifdef QT_ENABLE_DIAGNOSTICS
			// Self collision only skips neighbouring segments: shorter than the diameter, the next ones touch at rest.
			if (core.selfCollision)
			{
				uint32_t shortCount = 0;
				for (uint32_t s = 0; s < SegmentCount(); s++)
				{
					uint32_t v0, v1;
					SegmentEnds(s, v0, v1);
					const float length = (view.positions[core.vertices[v1]] - view.positions[core.vertices[v0]]).Length();
					if (length < 0.999f * 2.0f * core.radius)
						shortCount++;
				}

				if (shortCount > 0)
					QT_LOG_WARNING("Segments shape of softbody %d: %u of %u segments are shorter than the diameter (%.4f m), so self collision may jitter at rest. Make segments at least 2 * radius long",
						(int)core.body, shortCount, SegmentCount(), 2.0f * core.radius);
			}
#endif
		}

		// When its collider is removed: frees the per-body data. The shape can then be attached again.
		void OnDetach()
		{
			core.collider = ColliderHandle();
			core.vertices.clear();        core.vertices.shrink_to_fit();
			core.pointOfParticle.clear(); core.pointOfParticle.shrink_to_fit();
			core.packed.clear();          core.packed.shrink_to_fit();
			core.packedPrevious.clear();  core.packedPrevious.shrink_to_fit();
			segments.clear();             segments.shrink_to_fit();
			tree.Clear();
			core.pointTree.Clear();
			core.bounds = Math::Bounds::Zero();
			core.accelStale = true;
		}

		// After the body's particles changed. Given segments are kept as they are: remap them before, if indices moved.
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


		// Points: the segments' ends.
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

		// Ends whose swept leaf overlaps the bounds: the caller doesn't add this shape's radius. f may return false to stop.
		template <typename F>
		void QueryPoints(const Math::Bounds& bounds, F&& f) const
		{
			QT_ASSERT(!core.accelStale, "Prepare the shape before querying it");
			core.QueryPointTree(bounds, std::forward<F>(f));
		}

		// Ends that may touch the bounds: from the tree when it's current, otherwise all of them. f returns false to stop.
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

		// Segments.
		uint32_t SegmentCount() const { return (uint32_t)(segments.size() / 2); }

		// A segment's ends, as points (PointPosition / PointSoftbodyParticle).
		void SegmentEnds(uint32_t segment, uint32_t& v0, uint32_t& v1) const
		{
			v0 = segments[2 * segment];
			v1 = segments[2 * segment + 1];
		}

		// Segments whose bounds overlap the given bounds (not grown by the radius: the caller adds it). f returns false to stop.
		// Current after Refresh or Prepare.
		template <typename F>
		void QuerySegments(const Math::Bounds& bounds, F&& f) const
		{
			tree.Query(Simd::Bounds4::FromBounds(bounds), [&](int s) { return f((uint32_t)s); });
		}

		// ------ Shape interface ------

		// Just for uniformity with rigid shapes.
		Math::Vector3 ComputeUnitInertiaTensor() const { return Math::Vector3::Zero(); }
		float ComputeVolume() const { return 0.0f; }

		// Calls f(segment, maxT) for every segment the box may touch while moving along a unit direction for maxT. f may lower maxT.
		template <typename F>
		void SweepElements(const Math::Bounds& box, const Math::Vector3& direction, float maxT, F&& f) const
		{
			if (SegmentCount() == 0)
				return;

			// The leaves' bounds are exact: grow the box by the radius, so the tube around them is found too.
			const Math::Vector3 r(core.radius, core.radius, core.radius);
			tree.SweepBox(Math::Bounds::FromMinMax(box.min - r, box.max + r), direction, maxT, [&](int leaf, float& t) { f((uint32_t)leaf, t); });
		}

		// A segment as a shape cast proxy
		ShapeProxy ElementProxy(uint32_t segment) const
		{
			uint32_t v0, v1;
			SegmentEnds(segment, v0, v1);
			const Math::Vector3 ends[2] = { core.packed[v0], core.packed[v1] };
			return ShapeProxy::FromInline(ends, 2, core.radius);
		}

		// A shape cast's hit on a segment: its index in this shape, and its ends' weights at the axis point nearest to 'point'.
		void ElementHit(uint32_t segment, const Math::Vector3& point, int& outIndex, Math::Vector3& outBarycentric) const
		{
			uint32_t v0, v1;
			SegmentEnds(segment, v0, v1);

			const Math::Vector3& p = core.packed[v0];
			const Math::Vector3 axis = core.packed[v1] - p;
			const float lengthSqr = axis.LengthSqr();
			const float t = lengthSqr > 1e-12f ? std::clamp(Math::Vector3::Dot(point - p, axis) / lengthSqr, 0.0f, 1.0f) : 0.0f;

			outIndex = (int)segment;
			outBarycentric = Math::Vector3(1.0f - t, t, 0.0f);
		}

		// The body's particle indices of a segment's ends.
		void SegmentSoftbodyParticles(uint32_t segment, uint32_t& p0, uint32_t& p1) const
		{
			uint32_t v0, v1;
			SegmentEnds(segment, v0, v1);
			p0 = core.vertices[v0];
			p1 = core.vertices[v1];
		}

		// The nearest point the ray hits on the tube: each segment is a capsule. Rays starting inside the tube don't hit it.
		// worldPose is not used: the packed positions are in world space.
		// The hit's index is the segment's, in this shape. Its barycentric x, y are the weights of the segment's two ends.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			if (SegmentCount() == 0)
				return false;

			const float radius = core.radius;
			const float radiusSqr = radius * radius;
			bool found = false;

			// The ray against a capsule end (from Ericson, 5.3.2). False when starting inside, pointing away, or beyond maxT.
			auto hitEnd = [&](const Vector3& center, float maxT, float& outT)
				{
					const Vector3 m = r.origin - center;
					const float b = Vector3::Dot(m, r.direction);
					const float c = m.LengthSqr() - radiusSqr;
					if (c <= 0.0f || b > 0.0f)
						return false;

					const float discr = b * b - c;
					if (discr < 0.0f)
						return false;

					outT = -b - std::sqrt(discr);
					return outT >= 0.0f && outT <= maxT;
				};

			// The leaves' bounds are exact: sweep a box of the radius, so the tube around them is found too.
			tree.SweepBox(Math::Bounds(r.origin, Vector3(radius, radius, radius)), r.direction, r.distance, [&](int leaf, float& maxT)
				{
					uint32_t v0, v1;
					SegmentEnds((uint32_t)leaf, v0, v1);

					const Vector3& p = core.packed[v0];
					const Vector3& q = core.packed[v1];
					const Vector3 axis = q - p;
					const float lengthSqr = axis.LengthSqr();

					float best = maxT;
					bool hit = false;
					Vector3 normal;
					float alongHit = 0.0f;   // Where on the segment: 0 at its first end, 1 at its second

					// The side: the ray against the infinite cylinder, kept where it's between the ends.
					if (lengthSqr > 1e-12f)
					{
						const Vector3 m = r.origin - p;
						const float md = Vector3::Dot(m, axis);
						const float nd = Vector3::Dot(r.direction, axis);
						const Vector3 mPerp = m - (md / lengthSqr) * axis;
						const Vector3 nPerp = r.direction - (nd / lengthSqr) * axis;

						const float a = nPerp.LengthSqr();
						const float b = Vector3::Dot(mPerp, nPerp);
						const float c = mPerp.LengthSqr() - radiusSqr;

						// Outside the cylinder (c > 0), not running along it (a > 0), and heading towards it (b < 0).
						if (a > 1e-12f && c > 0.0f && b < 0.0f)
						{
							const float discr = b * b - a * c;
							if (discr >= 0.0f)
							{
								const float t = (-b - std::sqrt(discr)) / a;
								const float along = (md + t * nd) / lengthSqr;
								if (t >= 0.0f && t <= best && along >= 0.0f && along <= 1.0f)
								{
									const Vector3 h = r.origin + t * r.direction;
									best = t;
									hit = true;
									normal = (h - (p + along * axis)) * (1.0f / radius);
									alongHit = along;
								}
							}
						}
					}

					// The ends.
					float t;
					if (hitEnd(p, best, t))
					{
						best = t;
						hit = true;
						normal = (r.origin + t * r.direction - p) * (1.0f / radius);
						alongHit = 0.0f;
					}
					if (hitEnd(q, best, t))
					{
						best = t;
						hit = true;
						normal = (r.origin + t * r.direction - q) * (1.0f / radius);
						alongHit = 1.0f;
					}

					if (!hit)
						return;

					// Nearer hits only from here on.
					maxT = best;
					found = true;

					outHit.distance = best;
					outHit.worldPosition = r.origin + best * r.direction;
					outHit.worldNormal = normal;
					outHit.index = leaf;
					outHit.barycentric = Vector3(1.0f - alongHit, alongHit, 0.0f);   // The ends' weights at the hit point
				});

			return found;
		}
	};
}