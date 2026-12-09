#include "qtpch.h"
#include "BallJointRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <algorithm>
#include <cmath>

namespace Quanta
{
	BallJointRef::BallJointRef(JointHandle handle, PhysicsWorld* physicsWorld)
		: JointRefBase(handle, physicsWorld)
	{}

	bool BallJointRef::IsValid() const
	{
		return JointRefBase::IsValid() && GetMemoryLocation().GetJointType() == (int)kJointType;
	}

	JointType BallJointRef::GetType() const
	{
		return kJointType;
	}

	BallJoint& BallJointRef::GetInternalJoint() const
	{
		return physicsWorld->joints.GetInternalJoint<BallJoint>(handle);
	}

	void BallJointRef::GetFrames(Math::Quaternion& qA, Math::Quaternion& qB) const
	{
		const BallJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		qA = a != nullptr ? a->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		qB = b != nullptr ? b->rotation * joint.localAnchorB.rotation : joint.localAnchorB.rotation;
	}

	void BallJointRef::WakeAffectedBodies() const
	{
		// We only need to wake one of the bodies.
		// Since they are on the same island all the bodies will wake.
		physicsWorld->MarkToWake(GetBody());
	}

	// ---- Connection ----

	RigidbodyHandle BallJointRef::GetBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyA;
	}

	RigidbodyHandle BallJointRef::GetConnectedBody() const
	{
		if (!IsValid())
			return RigidbodyHandle(); // Invalid handle

		return GetInternalJoint().bodyB;
	}

	Math::Pose BallJointRef::GetAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const BallJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyA, joint.localAnchorA);
	}

	Math::Pose BallJointRef::GetConnectedAnchor() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		const BallJoint& joint = GetInternalJoint();
		return MassToBody(joint.bodyB, joint.localAnchorB);
	}

	void BallJointRef::SetAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.localAnchorA = BodyToMass(joint.bodyA, anchor);

		WakeAffectedBodies();
	}

	void BallJointRef::SetConnectedAnchor(const Math::Pose& anchor) const
	{
		QT_ASSERT(Validation::IsValidPose(anchor), "The joint anchor must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.localAnchorB = BodyToMass(joint.bodyB, anchor);

		WakeAffectedBodies();
	}

	// ---- Parameters ----

	float BallJointRef::GetCompliance() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().compliance;
	}

	void BallJointRef::SetCompliance(float compliance) const
	{
		QT_ASSERT(Validation::IsNonNegative(compliance), "The joint compliance can't be negative");

		if (!IsValid() || compliance < 0.0f)
			return;

		physicsWorld->joints.EditJoint<BallJoint>(handle).compliance = compliance;

		WakeAffectedBodies();
	}

	float BallJointRef::GetDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().damping;
	}

	void BallJointRef::SetDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<BallJoint>(handle).damping = damping;
	}

	float BallJointRef::GetFreeDamping() const
	{
		if (!IsValid())
			return 0.0f;

		return GetInternalJoint().freeDamping;
	}

	void BallJointRef::SetFreeDamping(float damping) const
	{
		QT_ASSERT(Validation::IsNonNegative(damping), "The joint damping can't be negative");

		if (!IsValid() || damping < 0.0f)
			return;

		physicsWorld->joints.EditJoint<BallJoint>(handle).freeDamping = damping;
	}

	void BallJointRef::SetCollisionEnabled(bool enabled) const
	{
		if (!IsValid())
			return;

		const BallJoint& joint = GetInternalJoint();
		SetIgnoreJointColliders(OwnerOf(joint.bodyA), OwnerOf(joint.bodyB), !enabled);

		WakeAffectedBodies();
	}

	// ---- Swing limits ----

	BallJointDescription::SwingShape BallJointRef::GetSwingShape() const
	{
		if (!IsValid())
			return BallJointDescription::SwingShape::Cone;

		return GetInternalJoint().swingShape;
	}

	void BallJointRef::SetSwingShape(BallJointDescription::SwingShape shape) const
	{
		if (!IsValid())
			return;

		physicsWorld->joints.EditJoint<BallJoint>(handle).swingShape = shape;

		WakeAffectedBodies();
	}

	void BallJointRef::SetSwingLimit(float halfAngle, float compliance, float restitution) const
	{
		SetSwingLimits(-halfAngle, halfAngle, -halfAngle, halfAngle, compliance, restitution);
	}

	void BallJointRef::SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float compliance, float restitution) const
	{
		QT_ASSERT(Validation::IsFinite(yMin) && Validation::IsFinite(yMax) && Validation::IsFinite(zMin) && Validation::IsFinite(zMax) && yMin <= yMax && zMin <= zMax, "A swing limit's minimum is larger than its maximum");
		QT_ASSERT(Validation::IsNonNegative(compliance) && Validation::IsInUnitRange(restitution), "The limit compliance can't be negative, and restitution must be in [0, 1]");

		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.swingYMin = { true, restitution, yMin, compliance };
		joint.swingYMax = { true, restitution, yMax, compliance };
		joint.swingZMin = { true, restitution, zMin, compliance };
		joint.swingZMax = { true, restitution, zMax, compliance };
		WakeAffectedBodies();
	}

	void BallJointRef::DisableSwingLimits() const
	{
		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.swingYMin.enabled = false;
		joint.swingYMax.enabled = false;
		joint.swingZMin.enabled = false;
		joint.swingZMax.enabled = false;
		WakeAffectedBodies();
	}

	JointLimit BallJointRef::GetMinSwingY() const { return IsValid() ? GetInternalJoint().swingYMin : JointLimit(); }
	JointLimit BallJointRef::GetMaxSwingY() const { return IsValid() ? GetInternalJoint().swingYMax : JointLimit(); }
	JointLimit BallJointRef::GetMinSwingZ() const { return IsValid() ? GetInternalJoint().swingZMin : JointLimit(); }
	JointLimit BallJointRef::GetMaxSwingZ() const { return IsValid() ? GetInternalJoint().swingZMax : JointLimit(); }

	void BallJointRef::SetMinSwingY(const JointLimit& limit) const 
	{ 
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<BallJoint>(handle).swingYMin = limit;
		WakeAffectedBodies();
	}

	void BallJointRef::SetMaxSwingY(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<BallJoint>(handle).swingYMax = limit;
		WakeAffectedBodies();
	}

	void BallJointRef::SetMinSwingZ(const JointLimit& limit) const 
	{ 
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		
		physicsWorld->joints.EditJoint<BallJoint>(handle).swingZMin = limit;
		WakeAffectedBodies();
	}

	void BallJointRef::SetMaxSwingZ(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
	
		physicsWorld->joints.EditJoint<BallJoint>(handle).swingZMax = limit;
		WakeAffectedBodies();
	}

	// ---- Twist limits ----

	void BallJointRef::SetTwistLimit(float min, float max, float compliance, float restitution) const
	{
		QT_ASSERT(Validation::IsFinite(min) && Validation::IsFinite(max) && min <= max, "The joint's minimum limit is larger than its maximum");
		QT_ASSERT(Validation::IsNonNegative(compliance) && Validation::IsInUnitRange(restitution), "The limit compliance can't be negative, and restitution must be in [0, 1]");

		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.twistMin = { true, restitution, min, compliance };
		joint.twistMax = { true, restitution, max, compliance };
		WakeAffectedBodies();
	}

	void BallJointRef::DisableTwistLimit() const
	{
		if (!IsValid())
			return;

		BallJoint& joint = physicsWorld->joints.EditJoint<BallJoint>(handle);
		joint.twistMin.enabled = false;
		joint.twistMax.enabled = false;
		WakeAffectedBodies();
	}

	JointLimit BallJointRef::GetMinTwist() const { return IsValid() ? GetInternalJoint().twistMin : JointLimit(); }
	JointLimit BallJointRef::GetMaxTwist() const { return IsValid() ? GetInternalJoint().twistMax : JointLimit(); }

	void BallJointRef::SetMinTwist(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;
		physicsWorld->joints.EditJoint<BallJoint>(handle).twistMin = limit;
		WakeAffectedBodies();
	}

	void BallJointRef::SetMaxTwist(const JointLimit& limit) const
	{
		QT_ASSERT(Validation::IsValidLimit(limit), "An enabled limit must be finite, with compliance >= 0 and restitution in [0, 1]");

		if (!IsValid())
			return;

		physicsWorld->joints.EditJoint<BallJoint>(handle).twistMax = limit;
		WakeAffectedBodies();
	}

	// ---- State read-outs ----

	Math::Quaternion BallJointRef::GetRelativeRotation() const
	{
		if (!IsValid())
			return Math::Quaternion::Identity();

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);
		return (qA.Conjugate() * qB).Normalized();
	}

	float BallJointRef::GetTwistAngle() const
	{
		if (!IsValid())
			return 0.0f;

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);

		Math::Vector3 swing;
		return BallJoint::Decompose(qA, qB, swing);
	}

	Math::Vector3 BallJointRef::GetSwingAngles() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		Math::Quaternion qA, qB;
		GetFrames(qA, qB);

		Math::Vector3 swing;
		BallJoint::Decompose(qA, qB, swing);
		return swing;
	}

	float BallJointRef::GetSwingAngle() const
	{
		return GetSwingAngles().Length();
	}

	Math::Vector3 BallJointRef::GetRelativeAngularVelocity() const
	{
		if (!IsValid())
			return Math::Vector3::Zero();

		const BallJoint& joint = GetInternalJoint();
		const RigidbodyVelocity* velA = GetRigidbodyVelocity(joint.bodyA);
		const RigidbodyVelocity* velB = GetRigidbodyVelocity(joint.bodyB);
		const Math::Vector3 wA = velA != nullptr ? velA->angularVel : Math::Vector3::Zero();
		const Math::Vector3 wB = velB != nullptr ? velB->angularVel : Math::Vector3::Zero();

		// In A's frame: x is the twist rate, y and z the swing rates.
		Math::Quaternion qA, qB;
		GetFrames(qA, qB);
		return qA.Conjugate().Rotate(wB - wA);
	}

	float BallJointRef::GetSeparation() const
	{
		if (!IsValid())
			return 0.0f;

		// The stored anchors are in each body's mass frame, which is where the body state is.
		const BallJoint& joint = GetInternalJoint();
		const RigidbodyState* a = GetRigidbodyState(joint.bodyA);
		const RigidbodyState* b = GetRigidbodyState(joint.bodyB);

		const Math::Vector3 pA = a != nullptr ? a->position + a->rotation.Rotate(joint.localAnchorA.position) : joint.localAnchorA.position;
		const Math::Vector3 pB = b != nullptr ? b->position + b->rotation.Rotate(joint.localAnchorB.position) : joint.localAnchorB.position;

		return Math::Vector3::Distance(pA, pB);
	}

	// ---- Limit status ----
	// The same tests as the solver, with a small tolerance: the solver leaves the joint at the limit, not past it.

	bool BallJointRef::IsAtSwingLimit() const
	{
		if (!IsValid())
			return false;

		const BallJoint& joint = GetInternalJoint();
		const Math::Vector3 swing = GetSwingAngles();
		constexpr float kTolerance = 1e-3f;

		auto reached = [&](const JointLimit& limit, float value, bool isMax)
			{
				return limit.enabled && (isMax ? value >= limit.limit - kTolerance : value <= limit.limit + kTolerance);
			};

		if (joint.swingShape == BallJointDescription::SwingShape::Pyramid)
		{
			return reached(joint.swingYMax, swing.y, true) || reached(joint.swingYMin, swing.y, false)
				|| reached(joint.swingZMax, swing.z, true) || reached(joint.swingZMin, swing.z, false);
		}

		// Cone: on or outside the ellipse quarter picked by the swing's signs.
		const JointLimit& sideY = swing.y >= 0.0f ? joint.swingYMax : joint.swingYMin;
		const JointLimit& sideZ = swing.z >= 0.0f ? joint.swingZMax : joint.swingZMin;
		if (!sideY.enabled && !sideZ.enabled)
			return false;

		constexpr float kPi = 3.14159265f;
		const float ellipseY = std::max(std::abs(sideY.enabled ? sideY.limit : kPi), 1e-4f);
		const float ellipseZ = std::max(std::abs(sideZ.enabled ? sideZ.limit : kPi), 1e-4f);
		const float f = (swing.y / ellipseY) * (swing.y / ellipseY) + (swing.z / ellipseZ) * (swing.z / ellipseZ);
		return f >= 1.0f - kTolerance;
	}

	bool BallJointRef::IsAtTwistLimit() const
	{
		if (!IsValid())
			return false;

		const BallJoint& joint = GetInternalJoint();
		const float twist = GetTwistAngle();
		constexpr float kTolerance = 1e-3f;

		return (joint.twistMax.enabled && twist >= joint.twistMax.limit - kTolerance)
			|| (joint.twistMin.enabled && twist <= joint.twistMin.limit + kTolerance);
	}
}
