#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>
#include <Quanta/Shapes/Sphere.h>

namespace Quanta
{
	inline bool TestMeshTriangle(const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal,
		const Sphere& sphere, const Math::Pose& pose, float margin, ContactManifold& out)
	{
		// We use one sided triangles. Only a sphere with its center above the triangle collides with it.

		using Math::Vector3;

		out.pointCount = 0;

		const Vector3& center = pose.position;
		if (Vector3::Dot(center - a, faceNormal) < 0.0f)
			return false;

		Vector3 bar;
		const Vector3 onTriangle = Math::ClosestPointOnTriangle(center, a, b, c, bar);

		const Vector3 delta = center - onTriangle;
		const float distance = delta.Length();
		if (distance > sphere.radius + margin)
			return false;

		// On the triangle's plane: the face normal is the only sensible direction.
		out.normal = distance > 1e-6f ? delta / distance : faceNormal;

		// Midway between the triangle and the sphere's surface.
		const Vector3 onSphere = center - sphere.radius * out.normal;
		out.points[0].point = 0.5f * (onTriangle + onSphere);
		out.points[0].depth = sphere.radius - distance;
		out.points[0].featureId = TriangleFeature::FromBarycentric(bar);
		out.pointCount = 1;

		return true;
	}
}