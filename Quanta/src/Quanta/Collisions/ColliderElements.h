#pragma once

#include <Quanta/Collisions/ShapeFeature.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	class PhysicsWorld;

	// The softbody particles of an element (by its shape index) of the collider's shape: 1, 2 or 3. 0 for Convex and mesh triangles.
	int GetColliderElementSoftbodyParticles(const PhysicsWorld& world, ColliderHandle collider, ShapeFeature feature, int index, int outParticles[3]);

	// A triangle element's corners in world space: a mesh or height field Triangle, or a SoftTriangle. False for other features.
	bool GetColliderElementTriangle(const PhysicsWorld& world, ColliderHandle collider, ShapeFeature feature, int index,
		Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC);
}