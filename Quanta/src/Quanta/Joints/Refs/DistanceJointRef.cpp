#include "qtpch.h"
#include "DistanceJointRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Softbodies/Softbody.h>

#include <algorithm>

namespace Quanta
{
	namespace
	{
		constexpr float kTolerance = 1e-4f;
	}

	DistanceJointRef::DistanceJointRef()
		: JointRefBase(JointHandle(), nullptr)
	{}

	DistanceJointRef::DistanceJointRef(JointHandle handle, PhysicsWorld* physicsWorld)
		: JointRefBase(handle, physicsWorld)
	{}

	bool DistanceJointRef::IsValid() const
	{
		if (!JointRefBase::IsValid())
			return false;

		const int type = GetMemoryLocation().GetJointType();
		return type == (int)JointType::DistanceRigidRigid || type == (int)JointType::DistanceParticleRigid || type == (int)JointType::DistanceParticleParticle;
	}

	JointType DistanceJointRef::GetType() const
	{
		return IsValid() ? (JointType)GetMemoryLocation().GetJointType() : JointType::DistanceRigidRigid;
	}

	DistanceJointSettings& DistanceJointRef::GetSettings() const
	{
		JointCollection& joints = physicsWorld->joints;

		switch (GetType())
		{
		case JointType::DistanceParticleRigid:    return joints.GetInternalJoint<DistanceJoint_ParticleRigid>(handle).settings;
		case JointType::DistanceParticleParticle: return joints.GetInternalJoint<DistanceJoint_ParticleParticle>(handle).settings;
		default:                                  return joints.GetInternalJoint<DistanceJoint_RigidRigid>(handle).settings;
		}
	}

	// ---- Connection ----

	// The stored rigid anchors are in the body's mass frame: these convert a point to and from the body's origin.
	namespace
	{
		Math::Pose PointPose(const Math::Vector3& point) { return Math::Pose(point, Math::Quaternion::Identity()); }
	}

	DistanceJointEnd DistanceJointRef::GetEnd() const
	{
		if (!IsValid())
			return DistanceJointEnd();

		JointCollection& joints = physicsWorld->joints;

		switch (GetType())
		{
		case JointType::DistanceRigidRigid:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_RigidRigid>(handle);
			return DistanceJointEnd::Rigidbody(joint.bodyA, MassToBody(joint.bodyA, PointPose(joint.localAnchorA)).position);
		}
		case JointType::DistanceParticleRigid:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_ParticleRigid>(handle);
			return DistanceJointEnd::Particle(joint.softbody, joint.particle);
		}
		default:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_ParticleParticle>(handle);
			return DistanceJointEnd::Particle(joint.softbodyA, joint.particleA);
		}
		}
	}

	DistanceJointEnd DistanceJointRef::GetConnectedEnd() const
	{
		if (!IsValid())
			return DistanceJointEnd();

		JointCollection& joints = physicsWorld->joints;

		// A rigid end with an invalid body is the world: its anchor is already in world space.
		auto rigidEnd = [&](RigidbodyHandle body, const Math::Vector3& localAnchor)
			{
				return body.IsValid()
					? DistanceJointEnd::Rigidbody(body, MassToBody(body, PointPose(localAnchor)).position)
					: DistanceJointEnd::World(localAnchor);
			};

		switch (GetType())
		{
		case JointType::DistanceRigidRigid:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_RigidRigid>(handle);
			return rigidEnd(joint.bodyB, joint.localAnchorB);
		}
		case JointType::DistanceParticleRigid:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_ParticleRigid>(handle);
			return rigidEnd(joint.body, joint.localAnchor);
		}
		default:
		{
			const auto& joint = joints.GetInternalJoint<DistanceJoint_ParticleParticle>(handle);
			return DistanceJointEnd::Particle(joint.softbodyB, joint.particleB);
		}
		}
	}

	void DistanceJointRef::SetAnchor(const Math::Vector3& anchor) const
	{
		QT_ASSERT(Validation::IsFinite(anchor), "The joint anchor must be finite");

		if (!IsValid() || GetType() != JointType::DistanceRigidRigid)
			return;   // only a rigidbody end has an anchor; end A is a particle otherwise

		auto& joint = physicsWorld->joints.EditJoint<DistanceJoint_RigidRigid>(handle);
		joint.localAnchorA = BodyToMass(joint.bodyA, PointPose(anchor)).position;

		WakeAffectedBodies();
	}

	void DistanceJointRef::SetConnectedAnchor(const Math::Vector3& anchor) const
	{
		QT_ASSERT(Validation::IsFinite(anchor), "The joint anchor must be finite");

		if (!IsValid())
			return;

		JointCollection& joints = physicsWorld->joints;

		switch (GetType())
		{
		case JointType::DistanceRigidRigid:
		{
			auto& joint = joints.EditJoint<DistanceJoint_RigidRigid>(handle);
			joint.localAnchorB = BodyToMass(joint.bodyB, PointPose(anchor)).position;   // the world keeps it in world space
			WakeAffectedBodies();
			break;
		}
		case JointType::DistanceParticleRigid:
		{
			auto& joint = joints.EditJoint<DistanceJoint_ParticleRigid>(handle);
			joint.localAnchor = BodyToMass(joint.body, PointPose(anchor)).position;
			WakeAffectedBodies();
			break;
		}
		default:
			break;   // end B is a particle: it has no anchor
		}
	}

	// ---- Parameters ----

	float DistanceJointRef::GetMinDistance() const { return IsValid() ? GetSettings().minDistance : 0.0f; }
	float DistanceJointRef::GetMaxDistance() const { return IsValid() ? GetSettings().maxDistance : 0.0f; }

	void DistanceJointRef::SetMinDistance(float distance) const
	{
		QT_ASSERT(Validation::IsNonNegative(distance), "The minimum distance can't be negative");
		QT_ASSERT(!IsValid() || distance <= GetSettings().maxDistance, "The minimum distance is larger than the maximum");

		if (!IsValid() || distance < 0.0f || distance > GetSettings().maxDistance)
			return;

		physicsWorld->joints.MarkDirty(handle);

		GetSettings().minDistance = distance;
		WakeAffectedBodies();
	}

	void DistanceJointRef::SetMaxDistance(float distance) const
	{
		QT_ASSERT(Validation::IsFinite(distance), "The maximum distance must be finite");
		QT_ASSERT(!IsValid() || distance >= GetSettings().minDistance, "The maximum distance is smaller than the minimum");

		if (!IsValid() || distance < GetSettings().minDistance)
			return;

		physicsWorld->joints.MarkDirty(handle);

		GetSettings().maxDistance = distance;
		WakeAffectedBodies();
	}

	void DistanceJointRef::SetLength(float length) const
	{
		SetRange(length, length);
	}

	void DistanceJointRef::SetRange(float min, float max) const
	{
		QT_ASSERT(Validation::IsNonNegative(min) && Validation::IsFinite(max) && min <= max, "The distance range needs 0 <= min <= max");

		if (!IsValid() || min < 0.0f || min > max)
			return;

		physicsWorld->joints.MarkDirty(handle);

		DistanceJointSettings& settings = GetSettings();
		settings.minDistance = min;
		settings.maxDistance = max;
		WakeAffectedBodies();
	}

	float DistanceJointRef::GetCompliance() const
	{
		return IsValid() ? GetSettings().compliance : 0.0f;
	}

	void DistanceJointRef::SetCompliance(float compliance) const
	{
		QT_ASSERT(Validation::IsNonNegative(compliance), "The joint compliance can't be negative");

		if (!IsValid() || compliance < 0.0f)
			return;

		physicsWorld->joints.MarkDirty(handle);

		GetSettings().compliance = compliance;
		WakeAffectedBodies();
	}

	float DistanceJointRef::GetDamping() const
	{
		return IsValid() ? GetSettings().damping : 0.0f;
	}

	void DistanceJointRef::SetDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.MarkDirty(handle);

		GetSettings().damping = damping;
	}

	void DistanceJointRef::SetCollisionEnabled(bool enabled) const
	{
		if (!IsValid())
			return;

		auto ownerOf = [](const DistanceJointEnd& end)
			{
				switch (end.kind)
				{
				case DistanceJointEnd::Kind::Rigidbody: return OwnerOf(end.rigidbody);
				case DistanceJointEnd::Kind::Particle:  return OwnerHandle(end.softbody);
				default:                                return OwnerHandle();   // the world
				}
			};

		SetIgnoreJointColliders(ownerOf(GetEnd()), ownerOf(GetConnectedEnd()), !enabled);
		WakeAffectedBodies();
	}

	// ---- State read-outs ----

	float DistanceJointRef::GetDistance() const
	{
		if (!IsValid())
			return 0.0f;

		return Math::Vector3::Distance(WorldPosition(GetEnd()), WorldPosition(GetConnectedEnd()));
	}

	float DistanceJointRef::GetRangeError() const
	{
		if (!IsValid())
			return 0.0f;

		const float distance = GetDistance();
		return std::abs(distance - GetSettings().Target(distance));
	}

	// ---- Limit status ----

	bool DistanceJointRef::IsAtMinDistance() const
	{
		return IsValid() && GetDistance() <= GetSettings().minDistance + kTolerance;
	}

	bool DistanceJointRef::IsAtMaxDistance() const
	{
		return IsValid() && GetDistance() >= GetSettings().maxDistance - kTolerance;
	}


	Math::Vector3 DistanceJointRef::WorldPosition(const DistanceJointEnd& end) const
	{
		switch (end.kind)
		{
		case DistanceJointEnd::Kind::Rigidbody:
		{
			// The end's anchor is relative to the body's origin: the body's pose takes it to the world.
			const RigidbodyState* state = GetRigidbodyState(end.rigidbody);
			if (state == nullptr)
				return end.anchor;

			const Math::Vector3 massAnchor = BodyToMass(end.rigidbody, PointPose(end.anchor)).position;
			return state->position + state->rotation.Rotate(massAnchor);
		}
		case DistanceJointEnd::Kind::Particle:
			return physicsWorld->softbodies.GetInternalSoftbody(end.softbody).particles[end.particle].pos;
		default:
			return end.anchor;
		}
	}

	void DistanceJointRef::WakeAffectedBodies() const
	{
		// We only need to wake one of the bodies.
		// Since they are on the same island all the bodies will wake.

		DistanceJointEnd endA = GetEnd();

		if (endA.kind == DistanceJointEnd::Kind::Rigidbody)
			physicsWorld->MarkToWake(endA.rigidbody);
		else if (endA.kind == DistanceJointEnd::Kind::Particle)
			physicsWorld->MarkToWake(endA.softbody);
	}
}
