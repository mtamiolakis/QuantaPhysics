#pragma once

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Shapes/SoftbodyParticlesShapeDescription.h>
#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Utilities/SoftbodyUtilities.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Collisions/Distance/ShapeProxy.h>

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include <algorithm>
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
		float requestedRadius = 0.0f;
		std::vector<uint32_t> requestedParticles; // The description's particles. Empty: the surface

		// The description's particles, or all of the body's.
		std::vector<uint32_t> ResolvedParticles(const SoftbodyView& view) const
		{
			if (!requestedParticles.empty())
				return requestedParticles;

			std::vector<uint32_t> all(view.positions.Size());
			for (uint32_t i = 0; i < (uint32_t)all.size(); i++)
				all[i] = i;
			return all;
		}

		// After an edit. Not attached yet: OnAttach builds from the new request.
		void Rebuild(const SoftbodyView& view)
		{
			if (core.collider.IsValid())
				BuildPrimitives(view, core.attachedVersion);
		}

		void BuildPrimitives(const SoftbodyView& view, uint32_t topologyVersion)
		{
			core.vertices = ResolvedParticles(view);
			core.BuildPointOfParticle(view.positions.Size());

			core.radius = requestedRadius;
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

		// ------ Editing (through SoftbodyParticlesShapeRef) ------
		// The first edit turns the default (all particles) into a list: particles the body gains later aren't added.

		// Adds body particles, skipping the ones already in the shape. Returns how many were added.
		uint32_t AddParticles(Collections::Span<uint32_t> particles, const SoftbodyView& view)
		{
			std::vector<uint32_t> current = ResolvedParticles(view);

			std::vector<uint8_t> used(view.positions.Size(), 0);
			for (const uint32_t particle : current)
				if (particle < used.size())
					used[particle] = 1;

			uint32_t added = 0;
			for (const uint32_t particle : particles)
			{
				QT_ASSERT(particle < used.size(), "Particle index out of range");
				if (particle >= used.size() || used[particle])
					continue;

				used[particle] = 1;
				current.push_back(particle);
				added++;
			}

			if (added > 0)
			{
				requestedParticles = std::move(current);
				Rebuild(view);
			}
			return added;
		}

		// Removes particles by their index in the shape. Returns how many were removed. Never removes them all: remove the collider instead.
		uint32_t RemoveParticles(Collections::Span<uint32_t> shapeParticleIndices, const SoftbodyView& view)
		{
			const std::vector<uint32_t> current = ResolvedParticles(view);
			const uint32_t count = (uint32_t)current.size();

			std::vector<uint8_t> removed(count, 0);
			for (const uint32_t p : shapeParticleIndices)
			{
				QT_ASSERT(p < count, "Shape particle index out of range");
				if (p < count)
					removed[p] = 1;
			}

			std::vector<uint32_t> kept;
			kept.reserve(count);
			for (uint32_t p = 0; p < count; p++)
				if (!removed[p])
					kept.push_back(current[p]);

			const uint32_t removedCount = count - (uint32_t)kept.size();
			QT_ASSERT(removedCount == 0 || !kept.empty(), "Removing every particle of a shape: remove its collider instead");
			if (removedCount == 0 || kept.empty())
				return 0;

			requestedParticles = std::move(kept);
			Rebuild(view);
			return removedCount;
		}

		// Called once, from the engine, when the shape's collider is added.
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
			core.vertices.clear();      core.vertices.shrink_to_fit();
			core.pointOfParticle.clear();  core.pointOfParticle.shrink_to_fit();
			core.packed.clear();        core.packed.shrink_to_fit();
			core.packedPrevious.clear();  core.packedPrevious.shrink_to_fit();
			core.pointTree.Clear();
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

		// Once per step, before being queried: the point tree covers where the points may go during the step.
		void Prepare(const SoftbodyView& view, float dt, const Math::Vector3& gravity)
		{
			core.Pack(view);
			core.PackPrevious(view);
			core.ComputeMotion(view, dt, gravity);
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

		// Points whose swept leaf overlaps the bounds: the caller doesn't add this shape's radius. f may return false to stop.
		template <typename F>
		void QueryPoints(const Math::Bounds& bounds, F&& f) const
		{
			QT_ASSERT(!core.accelStale, "Prepare the shape before querying it");
			core.QueryPointTree(bounds, std::forward<F>(f));
		}

		// Points that may touch the bounds: from the tree when it's current, otherwise all of them.
		// f should return false to stop.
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

		// ------ Shape interface ------

		// Just for uniformity with rigid shapes.
		Math::Vector3 ComputeUnitInertiaTensor() const { return Math::Vector3::Zero(); }
		float ComputeVolume() const { return 0.0f; }

		// Calls f(particle, maxT) for every particle the box may touch while moving along a unit direction for maxT.
		// f may lower maxT. A stale tree (between steps, or never prepared): every particle.
		template <typename F>
		void SweepElements(const Math::Bounds& box, const Math::Vector3& direction, float maxT, F&& f) const
		{
			if (core.accelStale)
			{
				float t = maxT;
				for (uint32_t i = 0; i < (uint32_t)core.packed.size(); i++)
					f(i, t);
				return;
			}

			const Math::Vector3 r(core.radius, core.radius, core.radius);
			core.pointTree.SweepBox(Math::Bounds::FromMinMax(box.min - r, box.max + r), direction, maxT, [&](int leaf, float& t) { f((uint32_t)leaf, t); });
		}

		// A particle as a shape cast proxy.
		ShapeProxy ElementProxy(uint32_t particle) const
		{
			return ShapeProxy::FromInline(&core.packed[particle], 1, core.radius);
		}

		// A shape cast's hit on a particle: its shape particle index, as raycasts report. Particles have no corner weights.
		void ElementHit(uint32_t shapeParticle, const Math::Vector3& point, int& outIndex, Math::Vector3& outBarycentric) const
		{
			outIndex = (int)shapeParticle;
			outBarycentric = Math::Vector3::Zero();
		}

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
					outHit.index = (int)i;   // The shape particle index
				};

			// Positions newer than the tree (between steps, or never prepared): scan them all.
			if (core.accelStale)
			{
				for (uint32_t i = 0; i < (uint32_t)core.packed.size(); i++)
					testParticle(i);
				return found;
			}

			core.pointTree.Raycast(r.origin, r.direction, r.distance, [&](int leaf, float& maxT)
				{
					testParticle((uint32_t)leaf);
					maxT = best;
				});

			return found;
		}
	};
}