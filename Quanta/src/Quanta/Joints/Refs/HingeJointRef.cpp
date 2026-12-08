#include "qtpch.h"
#include "HingeJointRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <algorithm>
#include <cmath>

namespace Quanta
{
	HingeJointRef::HingeJointRef(JointHandle handle, PhysicsWorld* physicsWorld)
		: JointRefBase(handle, physicsWorld)
	{}

	bool HingeJointRef::IsValid() const
	{
		return JointRefBase::IsValid() && GetMemoryLocation().GetJointType() == (int)kJointType;
	}

	JointType HingeJointRef::GetType() const
	{
		return kJointType;
	}

	HingeJoint& HingeJointRef::GetInternalJoint() const
	{
		return physicsWorld->joints.GetInternalJoint<HingeJoint>(handle);
	}

	// ---- Connection ----

	RigidbodyHandle HingeJointRef::GetBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyA;
	}

	RigidbodyHandle HingeJointRef::GetConnectedBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyB;
	}

	Math::Pose HingeJointRef::GetAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const HingeJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyA, joint.localAnchorA);
	}

	Math::Pose HingeJointRef::GetConnectedAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const HingeJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyB, joint.localAnchorB);
	}

	void HingeJointRef::SetAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		HingeJoint& joint = physicsWorld->joints.EditJoint<HingeJoint>(handle);
		joint.localAnchorA = BodyToMass(joint.bodyA, anchor);
	
		WakeAffectedBodies();
	}

	void HingeJointRef::SetConnectedAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		HingeJoint& joint = physicsWorld->joints.EditJoint<HingeJoint>(handle);
		joint.localAnchorB = BodyToMass(joint.bodyB, anchor);
	
		WakeAffectedBodies();
	}

	// ---- Parameters ----

	float HingeJointRef::GetCompliance() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().compliance;
	}

	void HingeJointRef::SetCompliance(float compliance) const
	{
		QT_ASSERT(Validation::IsNonNegative(compliance), "The joint compliance can't be negative");

		if (!IsValid() || compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<HingeJoint>(handle).compliance = compliance;
	
		WakeAffectedBodies();
	}

	float HingeJointRef::GetLinearDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().linearDamping;
	}

	void HingeJointRef::SetLinearDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<HingeJoint>(handle).linearDamping = damping;
	}

	float HingeJointRef::GetAngularDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().angularDamping;
	}

	void HingeJointRef::SetAngularDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<HingeJoint>(handle).angularDamping = damping;
	}

	void HingeJointRef::SetCollisionEnabled(bool enabled) const
	{
		if (!IsValid())
			return;

		const HingeJoint& joint = GetInternalJoint();
		SetIgnoreJointColliders(OwnerOf(joint.bodyA), OwnerOf(joint.bodyB), !enabled);
	
		WakeAffectedBodies();
	}

	// ---- Limits ----

	void HingeJointRef::SetLimits(float min, float max, float compliance, float restitution) const
	{
		QT_ASSERT(Validation::IsFinite(min) && Validation::IsFinite(max) && min <= max, "The joint's minimum limit is larger than its maximum");
		QT_ASSERT(Validation::IsNonNegative(compliance) && Validation::IsInUnitRange(restitution), "The limit compliance can't be negative, and restitution must be in [0, 1]");

		if (!IsValid() || min > max)
			return;

		HingeJoint& joint = physicsWorld->joints.EditJoint<HingeJoint>(handle);
		joint.minLimit = { true, restitution, min, compliance };
		joint.maxLimit = { true, restitution, max, compliance };
	
		WakeAffectedBodies();
	}

	void HingeJointRef::DisableLimits() const
	{
		if (!IsValid())
			return;

		HingeJoint& joint = physicsWorld->joints.EditJoint<HingeJoint>(handle);
		joint.minLimit.enabled = false;
		joint.maxLimit.enabled = false;
	
	
		WakeAffectedBodies();
	}

	JointLimit HingeJointRef::GetMinLimit() const { return IsValid() ? GetInternalJoint().minLimit : JointLimit(); }
	JointLimit HingeJointRef::GetMaxLimit() const { return IsValid() ? GetInternalJoint().maxLimit : JointLimit(); }

	void HingeJointRef::SetMinLimit(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<HingeJoint>(handle).minLimit = limit;
	
		WakeAffectedBodies();
	}
	
	void HingeJointRef::SetMaxLimit(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<HingeJoint>(handle).maxLimit = limit;
	
		WakeAffectedBodies();
	}

	// ---- Motor ----

	JointMotor HingeJointRef::GetMotor() const
	{
		return IsValid() ? GetInternalJoint().motor : JointMotor();
	}

	void HingeJointRef::SetMotor(const JointMotor& motor) const
	{
		QT_ASSERT(Validation::IsValidMotor(motor), "The motor target must be finite, with max force, compliance and damping >= 0");

		if (!IsValid() || motor.maxForce < 0.0f || motor.compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<HingeJoint>(handle).motor = motor;
	
		WakeAffectedBodies();
	}

	void HingeJointRef::SetMotorPosition(float angle, float maxTorque, float compliance) const
	{
		SetMotor({ JointMotor::Mode::Position, angle, maxTorque, compliance });
	}

	void HingeJointRef::SetMotorVelocity(float speed, float maxTorque) const
	{
		SetMotor({ JointMotor::Mode::Velocity, speed, maxTorque, 0.0f });
	}

	void HingeJointRef::DisableMotor() const
	{
		if (!IsValid())
			return;

		physicsWorld->joints.EditJoint<HingeJoint>(handle).motor.mode = JointMotor::Mode::Off;
	
		WakeAffectedBodies();
	}

	// ---- State read-outs ----
	float HingeJointRef::GetAngle() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);

		Math::Vector3 axis;
		return HingeJoint::HingeAngle(qA, qB, axis);
	}

	float HingeJointRef::GetAngularVelocity() const
	{
		if (!IsValid())
			return 0.0f;

		const HingeJoint& joint = GetInternalJoint();
		const RigidbodyVelocity* velA = GetRigidbodyVelocity(joint.bodyA);
		const RigidbodyVelocity* velB = GetRigidbodyVelocity(joint.bodyB);
		const Math::Vector3 wA = velA != nullptr ? velA->angularVel : Math::Vector3::Zero();
		const Math::Vector3 wB = velB != nullptr ? velB->angularVel : Math::Vector3::Zero();

		// About the hinge axis, which comes from A's frame like in the solver.
		Math::Quaternion qA, qB;
		GetFrames(qA, qB);
		const Math::Vector3 axis = qA.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));

		return Math::Vector3::Dot(wB - wA, axis);
	}

	float HingeJointRef::GetSeparation() const
	{
		if (!IsValid())
			return 0.0f;

		// The stored anchors are in each body's mass frame, which is where the body state is.
		const HingeJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		const Math::Vector3 pA = a != nullptr ? a->position + a->rotation.Rotate(joint.localAnchorA.position) : joint.localAnchorA.position;
		const Math::Vector3 pB = b != nullptr ? b->position + b->rotation.Rotate(joint.localAnchorB.position) : joint.localAnchorB.position;

		return Math::Vector3::Distance(pA, pB);
	}

	float HingeJointRef::GetAxisMisalignment() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);

		const Math::Vector3 axisA = qA.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));
		const Math::Vector3 axisB = qB.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));

		return std::atan2(Math::Vector3::Cross(axisA, axisB).Length(), Math::Vector3::Dot(axisA, axisB));
	}

	// ---- Limit status ----
	// The same tests as the solver, with a small tolerance: the solver leaves the joint at the limit, not past it.

	bool HingeJointRef::IsAtMinLimit() const
	{
		if (!IsValid())
			return false;

		const JointLimit& limit = GetInternalJoint().minLimit;
		return limit.enabled && GetAngle() <= limit.limit + 1e-3f;
	}

	bool HingeJointRef::IsAtMaxLimit() const
	{
		if (!IsValid())
			return false;

		const JointLimit& limit = GetInternalJoint().maxLimit;
		return limit.enabled && GetAngle() >= limit.limit - 1e-3f;
	}

	void HingeJointRef::GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const
	{
		const HingeJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		qA = a != nullptr ? a->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		qB = b != nullptr ? b->rotation * joint.localAnchorB.rotation : joint.localAnchorB.rotation;
	}

	void HingeJointRef::WakeAffectedBodies() const
	{
		// We only need to wake one of the bodies.
		// Since they are on the same island all the bodies will wake.
		physicsWorld->MarkToWake(GetBody());
	}
}
