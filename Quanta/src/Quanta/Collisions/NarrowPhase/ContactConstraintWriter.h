#pragma once

#include <algorithm>

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/PairContext.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Collisions/Contacts/ContactPairCache.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>

namespace Quanta
{
	// Converts contacts from the narrow phase to constraints and hands them to the contact pair cache.
	// Each call writes to its own stream, so this is thread safe.
	class ContactConstraintWriter
	{
	public:
		ContactConstraintWriter(ContactPairCache& cache, ContactConstraintCollection& constraints, const RigidbodyCollection& rigidbodies)
			: cache(cache), constraints(constraints), rigidbodies(rigidbodies)
		{}

		// Try to reuse the pair's last contact if its colliders barely moved since it was made.
		bool TryReuse(const PairContext& c)
		{
			return cache.TryReuse(c.channel, c.pair, c.PoseA(), c.PoseB(), c.colliderA.localPose, c.colliderB.localPose);
		}

		// Convex-Convex
		void WriteConvex(const PairContext& c, const ContactManifold& manifold)
		{
			const RigidbodyState* stateA = BodyState(c.colliderA.owner);
			const RigidbodyState* stateB = BodyState(c.colliderB.owner);

			RigidRigidContactConstraint cc = {};
			cc.ownerA = c.colliderA.owner;
			cc.ownerB = c.colliderB.owner;
			cc.normal = manifold.normal;
			cc.pointCount = manifold.pointCount;
			cc.rotationA = stateA != nullptr ? stateA->rotation : Math::Quaternion::Identity();
			cc.rotationB = stateB != nullptr ? stateB->rotation : Math::Quaternion::Identity();
			cc.material = RigidMaterial(c);

			for (int i = 0; i < manifold.pointCount; i++)
			{
				// The test gives one point per contact, midway between the two surfaces. Each body gets the point on its own surface.
				const Math::Vector3 onA = manifold.points[i].point + (0.5f * manifold.points[i].depth) * manifold.normal;
				const Math::Vector3 onB = manifold.points[i].point - (0.5f * manifold.points[i].depth) * manifold.normal;

				cc.points[i].anchorA = ToBodyLocal(c.colliderA.owner, onA);
				cc.points[i].anchorB = ToBodyLocal(c.colliderB.owner, onB);
				cc.points[i].offsetA = stateA != nullptr ? onA - stateA->position : onA;
				cc.points[i].offsetB = stateB != nullptr ? onB - stateB->position : onB;
				cc.points[i].featureId = manifold.points[i].featureId;
				cc.points[i].correctionLambda = 0.0f;
				cc.points[i].totalCorrectionLambda = 0.0f;
			}

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints, ContactDetectionPose::Make(c.PoseA(), c.PoseB(), c.colliderA.localPose, c.colliderB.localPose));
		}

		// Convex-NonConvex
		void WriteNonConvex(const PairContext& c, const NonConvexManifold& manifold)
		{
			const RigidbodyState* stateA = BodyState(c.colliderA.owner);
			const RigidbodyState* stateB = BodyState(c.colliderB.owner);

			RigidRigidNonConvexContactConstraint cc = {};
			cc.ownerA = c.colliderA.owner;
			cc.ownerB = c.colliderB.owner;
			cc.pointCount = manifold.pointCount;
			cc.rotationA = stateA != nullptr ? stateA->rotation : Math::Quaternion::Identity();
			cc.rotationB = stateB != nullptr ? stateB->rotation : Math::Quaternion::Identity();
			cc.material = RigidMaterial(c);

			for (int i = 0; i < manifold.pointCount; i++)
			{
				const NonConvexManifoldPoint& p = manifold.points[i];

				// Each body gets the point on its own surface.
				const Math::Vector3 onA = p.point + (0.5f * p.depth) * p.normal;
				const Math::Vector3 onB = p.point - (0.5f * p.depth) * p.normal;

				cc.points[i].anchorA = ToBodyLocal(c.colliderA.owner, onA);
				cc.points[i].anchorB = ToBodyLocal(c.colliderB.owner, onB);
				cc.points[i].offsetA = stateA != nullptr ? onA - stateA->position : onA;
				cc.points[i].offsetB = stateB != nullptr ? onB - stateB->position : onB;
				cc.points[i].featureId = p.featureId;
				cc.points[i].correctionLambda = 0.0f;
				cc.points[i].totalCorrectionLambda = 0.0f;
				cc.points[i].normal = p.normal;
				cc.points[i].triangle = p.triangle;
			}

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints, ContactDetectionPose::Make(c.PoseA(), c.PoseB(), c.colliderA.localPose, c.colliderB.localPose));
		}

		// Softbody Particle - Rigid
		void WriteParticleRigid(const PairContext& c, SoftbodyHandle softbody, uint32_t particle, float radius,
			const Collider& rigid, const ContactPoint& hit, uint32_t rigidTriangle = 0)
		{
			RigidParticleContactConstraint cc = {};
			cc.rigidOwner = rigid.owner;
			cc.localPointRigid = ToBodyLocal(rigid.owner, hit.point);
			cc.rigidTriangle = rigidTriangle;
			cc.softbody = softbody;
			cc.particle = particle;
			cc.particleRadius = radius;
			cc.normal = hit.normal;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Segment - Rigid
		void WriteSegmentRigid(const PairContext& c, SoftbodyHandle softbody, uint32_t segment, uint32_t particle0, uint32_t particle1, float t, float radius,
			const Collider& rigid, const ContactPoint& hit, uint32_t rigidTriangle = 0)
		{
			RigidSegmentContactConstraint cc = {};
			cc.rigidOwner = rigid.owner;
			cc.localPointRigid = ToBodyLocal(rigid.owner, hit.point);
			cc.rigidTriangle = rigidTriangle;
			cc.softbody = softbody;
			cc.segment = segment;
			cc.particles[0] = particle0;
			cc.particles[1] = particle1;
			cc.t = t;
			cc.segmentRadius = radius;
			cc.normal = hit.normal;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Triangle - Rigid
		void WriteTriangleRigid(const PairContext& c, SoftbodyHandle softbody, uint32_t triangle, const uint32_t particles[3], float thickness,
			const Collider& rigid, const TriangleContact& hit, uint32_t rigidTriangle = 0)
		{
			RigidTriangleContactConstraint cc = {};
			cc.softbody = softbody;
			cc.triangle = triangle;
			cc.particles[0] = particles[0];
			cc.particles[1] = particles[1];
			cc.particles[2] = particles[2];
			cc.barycentric = hit.bar;
			cc.rigidOwner = rigid.owner;
			cc.localPointRigid = ToBodyLocal(rigid.owner, hit.point);
			cc.rigidTriangle = rigidTriangle;
			cc.normal = hit.normal;
			cc.triangleContactRadius = thickness;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Particle - Softbody Particle
		void WriteParticleParticle(const PairContext& c, SoftbodyHandle bodyA, uint32_t particleA, SoftbodyHandle bodyB, uint32_t particleB, float distance)
		{
			ParticleParticleContactConstraint cc = {};
			cc.bodyA = bodyA;
			cc.bodyB = bodyB;
			cc.particleA = particleA;
			cc.particleB = particleB;
			cc.distance = distance;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Particle vs Softbody Segment
		void WriteParticleSegment(const PairContext& c, SoftbodyHandle bodyA, uint32_t particleA, SoftbodyHandle bodyB, uint32_t segmentB, uint32_t particleB0, uint32_t particleB1,
			float t, const Math::Vector3& normal, float distance)
		{
			ParticleSegmentContactConstraint cc = {};
			cc.bodyA = bodyA;
			cc.particleA = particleA;
			cc.bodyB = bodyB;
			cc.segmentB = segmentB;
			cc.particlesB[0] = particleB0;
			cc.particlesB[1] = particleB1;
			cc.t = t;
			cc.normal = normal;
			cc.distance = distance;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Particle vs Softbody Triangle
		void WriteParticleTriangle(const PairContext& c, SoftbodyHandle bodyA, uint32_t particleA, SoftbodyHandle bodyB, uint32_t triangleB, const uint32_t particlesB[3],
			const Math::Vector3& bar, const Math::Vector3& normal, float thickness)
		{
			ParticleTriangleContactConstraint cc = {};
			cc.bodyA = bodyA;
			cc.particleA = particleA;
			cc.bodyB = bodyB;
			cc.triangleB = triangleB;
			cc.particlesB[0] = particlesB[0];
			cc.particlesB[1] = particlesB[1];
			cc.particlesB[2] = particlesB[2];
			cc.barycentricB = bar;
			cc.normal = normal;
			cc.distance = thickness;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

		// Softbody Segment vs Softbody Segment
		void WriteSegmentSegment(const PairContext& c, SoftbodyHandle bodyA, uint32_t segmentA, uint32_t particleA0, uint32_t particleA1, float s,
			SoftbodyHandle bodyB, uint32_t segmentB, uint32_t particleB0, uint32_t particleB1, float t, const Math::Vector3& normal, float distance)
		{
			SegmentSegmentContactConstraint cc = {};
			cc.bodyA = bodyA;
			cc.segmentA = segmentA;
			cc.particlesA[0] = particleA0;
			cc.particlesA[1] = particleA1;
			cc.s = s;
			cc.bodyB = bodyB;
			cc.segmentB = segmentB;
			cc.particlesB[0] = particleB0;
			cc.particlesB[1] = particleB1;
			cc.t = t;
			cc.normal = normal;
			cc.distance = distance;
			cc.material.staticFriction = c.material.staticFriction;
			cc.material.kineticFriction = c.material.kineticFriction;

			cache.UpdateOrQueueAdd(c.channel, cc, c.pair, constraints);
		}

	private:
		ContactPairCache& cache;
		ContactConstraintCollection& constraints;
		const RigidbodyCollection& rigidbodies;

		// A world point in the owner's mass frame. For static colliders return the given point as is.
		Math::Vector3 ToBodyLocal(OwnerHandle owner, const Math::Vector3& worldPoint) const
		{
			const RigidbodyState* state = BodyState(owner);
			return state != nullptr ? state->rotation.Inverse().Rotate(worldPoint - state->position) : worldPoint;
		}

		/// The combined material, with rolling resistance scaled by the radius the pair rolls on.
		ContactSurfaceMaterialProperties RigidMaterial(const PairContext& c) const
		{
			const float a = RollingRadius(c.narrowCtx.shapes, c.colliderA.shape);
			const float b = RollingRadius(c.narrowCtx.shapes, c.colliderB.shape);
			const float radius = (a > 0.0f && b > 0.0f) ? std::min(a, b) : std::max(a, b);
			return { c.material.staticFriction, c.material.kineticFriction, c.material.restitution, c.material.rollingResistance * radius };
		}

		/// Round shapes roll on their radius, flat ones don't roll.
		static float RollingRadius(const ShapeCollection& shapes, const ShapeHandle shape)
		{
			switch (shape.GetShapeType())
			{
			case ShapeType::Sphere:  return shapes.Get<Sphere>(shape).radius;
			case ShapeType::Capsule: return shapes.Get<Capsule>(shape).radius;
			default:                 return 0.0f;
			}
		}

		const RigidbodyState* BodyState(OwnerHandle owner) const
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return nullptr;

			const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
			return &rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];
		}
	};
}