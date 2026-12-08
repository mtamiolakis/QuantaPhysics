#include "qtpch.h"
#include "FixedJointRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <cmath>

namespace Quanta
{
	FixedJointRef::FixedJointRef(JointHandle handle, PhysicsWorld* physicsWorld)
		: JointRefBase(handle, physicsWorld)
	{}

	bool FixedJointRef::IsValid() const
	{
		return JointRefBase::IsValid() && GetMemoryLocation().GetJointType() == (int)kJointType;
	}

	JointType FixedJointRef::GetType() const
	{
		return kJointType;
	}

	FixedJoint& FixedJointRef::GetInternalJoint() const
	{
		return physicsWorld->joints.GetInternalJoint<FixedJoint>(handle);
	}

	// ---- Connection ----

	RigidbodyHandle FixedJointRef::GetBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyA;
	}

	RigidbodyHandle FixedJointRef::GetConnectedBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyB;
	}

	Math::Pose FixedJointRef::GetAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const FixedJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyA, joint.localAnchorA);
	}

	Math::Pose FixedJointRef::GetConnectedAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const FixedJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyB, joint.localAnchorB);
	}

	void FixedJointRef::SetAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		FixedJoint& joint = physicsWorld->joints.EditJoint<FixedJoint>(handle);
		joint.localAnchorA = BodyToMass(joint.bodyA, anchor);

		WakeAffectedBodies();
	}

	void FixedJointRef::SetConnectedAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		FixedJoint& joint = physicsWorld->joints.EditJoint<FixedJoint>(handle);
		joint.localAnchorB = BodyToMass(joint.bodyB, anchor);

		WakeAffectedBodies();
	}

	// ---- Parameters ----

	float FixedJointRef::GetCompliance() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().compliance;
	}

	void FixedJointRef::SetCompliance(float compliance) const
	{
		QT_ASSERT(Validation::IsNonNegative(compliance), "The joint compliance can't be negative");

		if (!IsValid() || compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<FixedJoint>(handle).compliance = compliance;

		WakeAffectedBodies();
	}

	float FixedJointRef::GetLinearDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().linearDamping;
	}

	void FixedJointRef::SetLinearDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<FixedJoint>(handle).linearDamping = damping;
	}

	float FixedJointRef::GetAngularDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().angularDamping;
	}

	void FixedJointRef::SetAngularDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<FixedJoint>(handle).angularDamping = damping;
	}

	void FixedJointRef::SetCollisionEnabled(bool enabled) const
	{
		if (!IsValid())
			return;

		const FixedJoint& joint = GetInternalJoint();
		SetIgnoreJointColliders(OwnerOf(joint.bodyA), OwnerOf(joint.bodyB), !enabled);
	
		WakeAffectedBodies();
	}

	// ---- State read-outs 
	Math::Quaternion FixedJointRef::GetRelativeRotation() const
	{
		if (!IsValid())
			return Math::Quaternion::Identity();

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);
		return (qA.Conjugate() * qB).Normalized();
	}

	float FixedJointRef::GetSeparation() const
	{
		if (!IsValid())
			return 0.0f;

		// The stored anchors are in each body's mass frame, which is where the body state is.
		const FixedJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		const Math::Vector3 pA = a != nullptr ? a->position + a->rotation.Rotate(joint.localAnchorA.position) : joint.localAnchorA.position;
		const Math::Vector3 pB = b != nullptr ? b->position + b->rotation.Rotate(joint.localAnchorB.position) : joint.localAnchorB.position;

		return Math::Vector3::Distance(pA, pB);
	}

	float FixedJointRef::GetRotationError() const
	{
		if (!IsValid())
			return 0.0f;

		// The angle of the relative rotation, the shorter way round.
		const Math::Quaternion relative = GetRelativeRotation();
		const float sinHalf = std::sqrt(relative.x * relative.x + relative.y * relative.y + relative.z * relative.z);
		return 2.0f * std::atan2(sinHalf, std::abs(relative.w));
	}

	void FixedJointRef::GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const
	{
		const FixedJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		qA = a != nullptr ? a->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		qB = b != nullptr ? b->rotation * joint.localAnchorB.rotation : joint.localAnchorB.rotation;
	}

	void FixedJointRef::WakeAffectedBodies() const
	{
		// We only need to wake one of the bodies.
		// Since they are on the same island all the bodies will wake.
		physicsWorld->MarkToWake(GetBody());
	}
}
