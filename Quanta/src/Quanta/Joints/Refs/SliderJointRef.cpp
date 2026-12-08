#include "qtpch.h"
#include "SliderJointRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <cmath>

namespace Quanta
{
	SliderJointRef::SliderJointRef(JointHandle handle, PhysicsWorld* physicsWorld)
		: JointRefBase(handle, physicsWorld)
	{}

	bool SliderJointRef::IsValid() const
	{
		return JointRefBase::IsValid() && GetMemoryLocation().GetJointType() == (int)kJointType;
	}

	JointType SliderJointRef::GetType() const
	{
		return kJointType;
	}

	SliderJoint& SliderJointRef::GetInternalJoint() const
	{
		return physicsWorld->joints.GetInternalJoint<SliderJoint>(handle);
	}

	// ---- Connection ----

	RigidbodyHandle SliderJointRef::GetBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyA;
	}

	RigidbodyHandle SliderJointRef::GetConnectedBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyB;
	}

	Math::Pose SliderJointRef::GetAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const SliderJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyA, joint.localAnchorA);
	}

	Math::Pose SliderJointRef::GetConnectedAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const SliderJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyB, joint.localAnchorB);
	}

	void SliderJointRef::SetAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		SliderJoint& joint = physicsWorld->joints.EditJoint<SliderJoint>(handle);
		joint.localAnchorA = BodyToMass(joint.bodyA, anchor);
	
		WakeAffectedBodies();
	}

	void SliderJointRef::SetConnectedAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		SliderJoint& joint = physicsWorld->joints.EditJoint<SliderJoint>(handle);
		joint.localAnchorB = BodyToMass(joint.bodyB, anchor);
	
		WakeAffectedBodies();
	}

	// ---- Parameters ----

	float SliderJointRef::GetCompliance() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().compliance;
	}

	void SliderJointRef::SetCompliance(float compliance) const
	{
		QT_ASSERT(Validation::IsNonNegative(compliance), "The joint compliance can't be negative");

		if (!IsValid() || compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<SliderJoint>(handle).compliance = compliance;
	
		WakeAffectedBodies();
	}

	float SliderJointRef::GetLinearDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().linearDamping;
	}

	void SliderJointRef::SetLinearDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<SliderJoint>(handle).linearDamping = damping;
	}

	float SliderJointRef::GetAngularDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().angularDamping;
	}

	void SliderJointRef::SetAngularDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<SliderJoint>(handle).angularDamping = damping;
	}

	void SliderJointRef::SetCollisionEnabled(bool enabled) const
	{
		if (!IsValid())
			return;

		const SliderJoint& joint = GetInternalJoint();
		SetIgnoreJointColliders(OwnerOf(joint.bodyA), OwnerOf(joint.bodyB), !enabled);
	
		WakeAffectedBodies();
	}

	// ---- Limits ----

	void SliderJointRef::SetLimits(float min, float max, float compliance, float restitution) const
	{
		QT_ASSERT(Validation::IsFinite(min) && Validation::IsFinite(max) && min <= max, "The joint's minimum limit is larger than its maximum");
		QT_ASSERT(Validation::IsNonNegative(compliance) && Validation::IsInUnitRange(restitution), "The limit compliance can't be negative, and restitution must be in [0, 1]");

		if (!IsValid() || min > max)
			return;

		SliderJoint& joint = physicsWorld->joints.EditJoint<SliderJoint>(handle);
		joint.minLimit = { true, restitution, min, compliance };
		joint.maxLimit = { true, restitution, max, compliance };
	
		WakeAffectedBodies();
	}

	void SliderJointRef::DisableLimits() const
	{
		if (!IsValid())
			return;

		SliderJoint& joint = physicsWorld->joints.EditJoint<SliderJoint>(handle);
		joint.minLimit.enabled = false;
		joint.maxLimit.enabled = false;
	
		WakeAffectedBodies();
	}

	JointLimit SliderJointRef::GetMinLimit() const { return IsValid() ? GetInternalJoint().minLimit : JointLimit(); }
	JointLimit SliderJointRef::GetMaxLimit() const { return IsValid() ? GetInternalJoint().maxLimit : JointLimit(); }

	void SliderJointRef::SetMinLimit(const JointLimit& limit) const 
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<SliderJoint>(handle).minLimit = limit;
	
		WakeAffectedBodies();
	}

	void SliderJointRef::SetMaxLimit(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<SliderJoint>(handle).maxLimit = limit;
	
		WakeAffectedBodies();
	}

	// ---- Motor ----

	JointMotor SliderJointRef::GetMotor() const
	{
		return IsValid() ? GetInternalJoint().motor : JointMotor();
	}

	void SliderJointRef::SetMotor(const JointMotor& motor) const
	{
		QT_ASSERT(Validation::IsValidMotor(motor), "The motor target must be finite, with max force, compliance and damping >= 0");

		if (!IsValid() || motor.maxForce < 0.0f || motor.compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<SliderJoint>(handle).motor = motor;
	
		WakeAffectedBodies();
	}

	void SliderJointRef::SetMotorPosition(float position, float maxForce, float compliance) const
	{
		SetMotor({ JointMotor::Mode::Position, position, maxForce, compliance });
	}

	void SliderJointRef::SetMotorVelocity(float speed, float maxForce) const
	{
		SetMotor({ JointMotor::Mode::Velocity, speed, maxForce, 0.0f });
	}

	void SliderJointRef::DisableMotor() const
	{
		if (!IsValid())
			return;

		physicsWorld->joints.EditJoint<SliderJoint>(handle).motor.mode = JointMotor::Mode::Off;
	
		WakeAffectedBodies();
	}

	// ---- State read-outs ----
	float SliderJointRef::GetPosition() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Vector3 pA, pB, axis;
		GetAnchors(pA, pB, axis);
		return Math::Vector3::Dot(pB - pA, axis);
	}

	float SliderJointRef::GetVelocity() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Vector3 pA, pB, axis;
		GetAnchors(pA, pB, axis);

		// Each anchor's velocity: the body's, plus its spin carrying the anchor around the center of mass.
		const SliderJoint& joint = GetInternalJoint();
		auto anchorVelocity = [&](RigidbodyHandle body, const Math::Vector3& anchor)
			{
				const RigidbodyState* state = GetRigidbodyState(body);
				const RigidbodyVelocity* velocity = GetRigidbodyVelocity(body);
				if (state == nullptr || velocity == nullptr)
					return Math::Vector3::Zero();

				return velocity->linearVel + Math::Vector3::Cross(velocity->angularVel, anchor - state->position);
			};

		const Math::Vector3 vA = anchorVelocity(joint.bodyA, pA);
		const Math::Vector3 vB = anchorVelocity(joint.bodyB, pB);
		return Math::Vector3::Dot(vB - vA, axis);
	}

	float SliderJointRef::GetSidewaysError() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Vector3 pA, pB, axis;
		GetAnchors(pA, pB, axis);

		const Math::Vector3 offset = pB - pA;
		return (offset - Math::Vector3::Dot(offset, axis) * axis).Length();
	}

	float SliderJointRef::GetRotationError() const
	{
		if (!IsValid())
			return 0.0f;

		const SliderJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		const Math::Quaternion qA = a != nullptr ? a->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		const Math::Quaternion qB = b != nullptr ? b->rotation * joint.localAnchorB.rotation : joint.localAnchorB.rotation;

		// The angle of the relative rotation, the shorter way round.
		const Math::Quaternion relative = (qA.Conjugate() * qB).Normalized();
		const float sinHalf = std::sqrt(relative.x * relative.x + relative.y * relative.y + relative.z * relative.z);
		return 2.0f * std::atan2(sinHalf, std::abs(relative.w));
	}

	// ---- Limit status ----
	// The same tests as the solver, with a small tolerance: the solver leaves the joint at the limit, not past it.

	bool SliderJointRef::IsAtMinLimit() const
	{
		if (!IsValid())
			return false;

		const JointLimit& limit = GetInternalJoint().minLimit;
		return limit.enabled && GetPosition() <= limit.limit + 1e-4f;
	}

	bool SliderJointRef::IsAtMaxLimit() const
	{
		if (!IsValid())
			return false;

		const JointLimit& limit = GetInternalJoint().maxLimit;
		return limit.enabled && GetPosition() >= limit.limit - 1e-4f;
	}

	void SliderJointRef::GetAnchors(Math::Vector3& pA, Math::Vector3& pB, Math::Vector3& axis) const
	{
		// The stored anchors are in each body's mass frame, which is where the body state is.
		const SliderJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		pA = a != nullptr ? a->position + a->rotation.Rotate(joint.localAnchorA.position) : joint.localAnchorA.position;
		pB = b != nullptr ? b->position + b->rotation.Rotate(joint.localAnchorB.position) : joint.localAnchorB.position;

		const Math::Quaternion qA = a != nullptr ? a->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		axis = qA.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));
	}

	void SliderJointRef::WakeAffectedBodies() const
	{
		// We only need to wake one of the bodies.
		// Since they are on the same island all the bodies will wake.
		physicsWorld->MarkToWake(GetBody());
	}
}
