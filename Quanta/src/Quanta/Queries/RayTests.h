#pragma once

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <cassert>

namespace Quanta
{
	inline bool RaycastShape(const Math::Ray& r, ShapeHandle handle, const Math::Pose& worldPose, const ShapeCollection& shapes, RayShapeHit& outHit)
	{
		switch (handle.GetShapeType())
		{
		case ShapeType::Box:
		{
			const Box& shape = shapes.Get<Box>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::Sphere:
		{
			const Sphere& shape = shapes.Get<Sphere>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::Capsule:
		{
			const Capsule& shape = shapes.Get<Capsule>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::SoftbodyParticles:
		{
			const SoftbodyParticlesShape& shape = shapes.Get<SoftbodyParticlesShape>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::SoftbodyTriangles:
		{
			const SoftbodyTrianglesShape& shape = shapes.Get<SoftbodyTrianglesShape>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		}

		assert(false);
		return false; // We should never reach here.
	}

	inline bool RaycastBounds(const Math::Bounds& b, const Math::Vector3& origin, const Math::Vector3 invDir, float maxDistance)
	{
		float tMin = 0.0f;
		float tMax = maxDistance;

		for (int i = 0; i < 3; i++)
		{
			// Parallel to this slab (direction ~0, so 1/direction is huge or infinite):
			// only a hit if the origin is between its two planes.
			if (std::abs(invDir[i]) > 1e8f)
			{
				if (origin[i] < b.min[i] || origin[i] > b.max[i])
					return false;
				continue;
			}

			float t1 = (b.min[i] - origin[i]) * invDir[i];
			float t2 = (b.max[i] - origin[i]) * invDir[i];
			if (t1 > t2)
				std::swap(t1, t2);

			tMin = std::max(tMin, t1);
			tMax = std::min(tMax, t2);

			if (tMin > tMax)
				return false;
		}

		return true;
	}

}