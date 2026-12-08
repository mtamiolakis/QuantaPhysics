#include "qtpch.h"
#include "ColliderElements.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	int GetColliderElementSoftbodyParticles(const PhysicsWorld& world, const ColliderHandle collider, const ShapeFeature feature, const int index, int outParticles[3])
	{
		const ShapeHandle shape = world.colliders.GetInternalCollider(collider).shape;

		switch (feature)
		{
		case ShapeFeature::SoftParticle:
			outParticles[0] = (int)world.shapes.Get<SoftbodyParticlesShape>(shape).PointSoftbodyParticle((uint32_t)index);
			return 1;

		case ShapeFeature::SoftSegment:
		{
			uint32_t p0, p1;
			world.shapes.Get<SoftbodySegmentsShape>(shape).SegmentSoftbodyParticles((uint32_t)index, p0, p1);
			outParticles[0] = (int)p0;
			outParticles[1] = (int)p1;
			return 2;
		}

		case ShapeFeature::SoftTriangle:
		{
			uint32_t p0, p1, p2;
			world.shapes.Get<SoftbodyTrianglesShape>(shape).TriangleSoftbodyParticles((uint32_t)index, p0, p1, p2);
			outParticles[0] = (int)p0;
			outParticles[1] = (int)p1;
			outParticles[2] = (int)p2;
			return 3;
		}

		default:
			return 0;
		}
	}

	bool GetColliderElementTriangle(const PhysicsWorld& world, const ColliderHandle collider, const ShapeFeature feature, const int index,
		Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC)
	{
		const Collider& c = world.colliders.GetInternalCollider(collider);

		if (feature == ShapeFeature::Triangle)
		{
			// Mesh and height field triangles are in the shape's space.
			if (c.shape.GetShapeType() == ShapeType::TriangleMesh)
				world.shapes.Get<TriangleMesh>(c.shape).GetTriangle((uint32_t)index, outA, outB, outC);
			else
				world.shapes.Get<HeightField>(c.shape).GetTriangle((uint32_t)index, outA, outB, outC);

			const Math::Pose& pose = world.colliders.GetInternalColliderWorldPose(collider);
			outA = pose.LocalToWorld(outA);
			outB = pose.LocalToWorld(outB);
			outC = pose.LocalToWorld(outC);
			return true;
		}

		if (feature == ShapeFeature::SoftTriangle)
		{
			int particles[3];
			GetColliderElementSoftbodyParticles(world, collider, feature, index, particles);

			const Softbody& body = world.softbodies.GetInternalSoftbody(SoftbodyHandle(c.owner.GetOwnerHandle()));
			outA = body.particles[particles[0]].pos;
			outB = body.particles[particles[1]].pos;
			outC = body.particles[particles[2]].pos;
			return true;
		}

		return false;
	}
}