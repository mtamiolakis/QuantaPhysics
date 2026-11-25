#pragma once

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <Quanta/Diagnostics/Assert.h>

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
		case ShapeType::ConvexHull:
		{
			const ConvexHull& shape = shapes.Get<ConvexHull>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}

		case ShapeType::TriangleMesh:
		{
			const TriangleMesh& shape = shapes.Get<TriangleMesh>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::HeightField:
		{
			const HeightField& shape = shapes.Get<HeightField>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}

		case ShapeType::SoftbodyParticles:
		{
			const SoftbodyParticlesShape& shape = shapes.Get<SoftbodyParticlesShape>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::SoftbodySegments:
		{
			const SoftbodySegmentsShape& shape = shapes.Get<SoftbodySegmentsShape>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		case ShapeType::SoftbodyTriangles:
		{
			const SoftbodyTrianglesShape& shape = shapes.Get<SoftbodyTrianglesShape>(handle);
			return shape.Raycast(r, worldPose, outHit);
		}
		}

		QT_ASSERT(false, "Raycast isn't supported for this shape type");
		return false; // We should never reach here.
	}
}