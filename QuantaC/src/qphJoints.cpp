#include "qphConvert.h"

namespace
{
	Quanta::PhysicsWorld* World(const qphWorld* world) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world)); }
	Quanta::DistanceJointRef DistanceRef(const qphWorld* world, qphJointHandle joint) { return World(world)->GetDistanceJointRef(ToCpp(joint)); }
	Quanta::FixedJointRef FixedRef(const qphWorld* world, qphJointHandle joint) { return World(world)->GetFixedJointRef(ToCpp(joint)); }
	Quanta::BallJointRef BallRef(const qphWorld* world, qphJointHandle joint) { return World(world)->GetBallJointRef(ToCpp(joint)); }
	Quanta::HingeJointRef HingeRef(const qphWorld* world, qphJointHandle joint) { return World(world)->GetHingeJointRef(ToCpp(joint)); }
	Quanta::SliderJointRef SliderRef(const qphWorld* world, qphJointHandle joint) { return World(world)->GetSliderJointRef(ToCpp(joint)); }
}

qphDistanceJointEnd qphDistanceJointEnd_World(qphVec3 point) { return ToC(Quanta::DistanceJointEnd::World(ToCpp(point))); }
qphDistanceJointEnd qphDistanceJointEnd_Rigidbody(qphRigidbodyHandle body, qphVec3 anchor) { return ToC(Quanta::DistanceJointEnd::Rigidbody(ToCpp(body), ToCpp(anchor))); }
qphDistanceJointEnd qphDistanceJointEnd_Particle(qphSoftbodyHandle body, int32_t particleIndex) { return ToC(Quanta::DistanceJointEnd::Particle(ToCpp(body), particleIndex)); }

qphDistanceJointDescription qphDefaultDistanceJointDescription(void)
{
	const Quanta::Math::Vector3 origin(0.0f, 0.0f, 0.0f);
	return ToC(Quanta::DistanceJointDescription(Quanta::DistanceJointEnd::Rigidbody(Quanta::RigidbodyHandle(), origin), Quanta::DistanceJointEnd::World(origin), 1.0f));
}

qphFixedJointDescription qphDefaultFixedJointDescription(void) { return ToC(Quanta::FixedJointDescription(Quanta::RigidbodyHandle(), Quanta::Math::Pose::Identity(), Quanta::Math::Pose::Identity())); }
qphBallJointDescription qphDefaultBallJointDescription(void) { return ToC(Quanta::BallJointDescription(Quanta::RigidbodyHandle(), Quanta::Math::Pose::Identity(), Quanta::Math::Pose::Identity())); }
qphHingeJointDescription qphDefaultHingeJointDescription(void) { return ToC(Quanta::HingeJointDescription(Quanta::RigidbodyHandle(), Quanta::Math::Pose::Identity(), Quanta::Math::Pose::Identity())); }
qphSliderJointDescription qphDefaultSliderJointDescription(void) { return ToC(Quanta::SliderJointDescription(Quanta::RigidbodyHandle(), Quanta::Math::Pose::Identity(), Quanta::Math::Pose::Identity())); }

qphJointHandle qphWorld_AddDistanceJoint(qphWorld* world, const qphDistanceJointDescription* desc) { return ToC(ToCpp(world)->AddDistanceJoint(ToCpp(*desc))); }
qphJointHandle qphWorld_AddFixedJoint(qphWorld* world, const qphFixedJointDescription* desc) { return ToC(ToCpp(world)->AddFixedJoint(ToCpp(*desc))); }
qphJointHandle qphWorld_AddBallJoint(qphWorld* world, const qphBallJointDescription* desc) { return ToC(ToCpp(world)->AddBallJoint(ToCpp(*desc))); }
qphJointHandle qphWorld_AddHingeJoint(qphWorld* world, const qphHingeJointDescription* desc) { return ToC(ToCpp(world)->AddHingeJoint(ToCpp(*desc))); }
qphJointHandle qphWorld_AddSliderJoint(qphWorld* world, const qphSliderJointDescription* desc) { return ToC(ToCpp(world)->AddSliderJoint(ToCpp(*desc))); }
bool qphWorld_JointExists(const qphWorld* world, qphJointHandle joint) { return ToCpp(world)->JointExists(ToCpp(joint)); }
void qphWorld_RemoveJoint(qphWorld* world, qphJointHandle joint) { ToCpp(world)->RemoveJoint(ToCpp(joint)); }
int32_t qphWorld_GetJointCount(const qphWorld* world) { return ToCpp(world)->GetJointCount(); }

qphJointHandleSpan qphRigidbody_GetAttachedJoints(const qphWorld* world, qphRigidbodyHandle body) { return ToC(World(world)->GetRigidbodyRef(ToCpp(body)).GetAttachedJoints()); }
qphJointHandleSpan qphSoftbody_GetAttachedJoints(const qphWorld* world, qphSoftbodyHandle body) { return ToC(World(world)->GetSoftbodyRef(ToCpp(body)).GetAttachedJoints()); }

// Distance joint
float qphDistanceJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetBreakForce(); }
void qphDistanceJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force) { DistanceRef(world, joint).SetBreakForce(force); }
float qphDistanceJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetBreakTorque(); }
void qphDistanceJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque) { DistanceRef(world, joint).SetBreakTorque(torque); }
qphVec3 qphDistanceJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint) { return ToC(DistanceRef(world, joint).GetReactionForce()); }
qphVec3 qphDistanceJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint) { return ToC(DistanceRef(world, joint).GetReactionTorque()); }
qphJointType qphDistanceJoint_GetType(const qphWorld* world, qphJointHandle joint) { return (qphJointType)DistanceRef(world, joint).GetType(); }
qphDistanceJointEnd qphDistanceJoint_GetEnd(const qphWorld* world, qphJointHandle joint) { return ToC(DistanceRef(world, joint).GetEnd()); }
qphDistanceJointEnd qphDistanceJoint_GetConnectedEnd(const qphWorld* world, qphJointHandle joint) { return ToC(DistanceRef(world, joint).GetConnectedEnd()); }
void qphDistanceJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphVec3 anchor) { DistanceRef(world, joint).SetAnchor(ToCpp(anchor)); }
void qphDistanceJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphVec3 anchor) { DistanceRef(world, joint).SetConnectedAnchor(ToCpp(anchor)); }
float qphDistanceJoint_GetMinDistance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetMinDistance(); }
void qphDistanceJoint_SetMinDistance(qphWorld* world, qphJointHandle joint, float distance) { DistanceRef(world, joint).SetMinDistance(distance); }
float qphDistanceJoint_GetMaxDistance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetMaxDistance(); }
void qphDistanceJoint_SetMaxDistance(qphWorld* world, qphJointHandle joint, float distance) { DistanceRef(world, joint).SetMaxDistance(distance); }
void qphDistanceJoint_SetLength(qphWorld* world, qphJointHandle joint, float length) { DistanceRef(world, joint).SetLength(length); }
void qphDistanceJoint_SetRange(qphWorld* world, qphJointHandle joint, float min, float max) { DistanceRef(world, joint).SetRange(min, max); }
float qphDistanceJoint_GetCompliance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetCompliance(); }
void qphDistanceJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance) { DistanceRef(world, joint).SetCompliance(compliance); }
float qphDistanceJoint_GetDamping(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetDamping(); }
void qphDistanceJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping) { DistanceRef(world, joint).SetDamping(damping); }
void qphDistanceJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled) { DistanceRef(world, joint).SetCollisionEnabled(enabled); }
float qphDistanceJoint_GetDistance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetDistance(); }
float qphDistanceJoint_GetRangeError(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).GetRangeError(); }
bool qphDistanceJoint_IsAtMinDistance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).IsAtMinDistance(); }
bool qphDistanceJoint_IsAtMaxDistance(const qphWorld* world, qphJointHandle joint) { return DistanceRef(world, joint).IsAtMaxDistance(); }

// Fixed joint
float qphFixedJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetBreakForce(); }
void qphFixedJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force) { FixedRef(world, joint).SetBreakForce(force); }
float qphFixedJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetBreakTorque(); }
void qphFixedJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque) { FixedRef(world, joint).SetBreakTorque(torque); }
qphVec3 qphFixedJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetReactionForce()); }
qphVec3 qphFixedJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetReactionTorque()); }
qphRigidbodyHandle qphFixedJoint_GetBody(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetBody()); }
qphRigidbodyHandle qphFixedJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetConnectedBody()); }
qphPose qphFixedJoint_GetAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetAnchor()); }
qphPose qphFixedJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetConnectedAnchor()); }
void qphFixedJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { FixedRef(world, joint).SetAnchor(ToCpp(anchor)); }
void qphFixedJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { FixedRef(world, joint).SetConnectedAnchor(ToCpp(anchor)); }
float qphFixedJoint_GetCompliance(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetCompliance(); }
void qphFixedJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance) { FixedRef(world, joint).SetCompliance(compliance); }
float qphFixedJoint_GetDamping(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetDamping(); }
void qphFixedJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping) { FixedRef(world, joint).SetDamping(damping); }
void qphFixedJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled) { FixedRef(world, joint).SetCollisionEnabled(enabled); }
qphQuat qphFixedJoint_GetRelativeRotation(const qphWorld* world, qphJointHandle joint) { return ToC(FixedRef(world, joint).GetRelativeRotation()); }
float qphFixedJoint_GetSeparation(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetSeparation(); }
float qphFixedJoint_GetRotationError(const qphWorld* world, qphJointHandle joint) { return FixedRef(world, joint).GetRotationError(); }

// Ball joint
float qphBallJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetBreakForce(); }
void qphBallJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force) { BallRef(world, joint).SetBreakForce(force); }
float qphBallJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetBreakTorque(); }
void qphBallJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque) { BallRef(world, joint).SetBreakTorque(torque); }
qphVec3 qphBallJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetReactionForce()); }
qphVec3 qphBallJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetReactionTorque()); }
qphRigidbodyHandle qphBallJoint_GetBody(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetBody()); }
qphRigidbodyHandle qphBallJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetConnectedBody()); }
qphPose qphBallJoint_GetAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetAnchor()); }
qphPose qphBallJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetConnectedAnchor()); }
void qphBallJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { BallRef(world, joint).SetAnchor(ToCpp(anchor)); }
void qphBallJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { BallRef(world, joint).SetConnectedAnchor(ToCpp(anchor)); }
float qphBallJoint_GetCompliance(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetCompliance(); }
void qphBallJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance) { BallRef(world, joint).SetCompliance(compliance); }
float qphBallJoint_GetDamping(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetDamping(); }
void qphBallJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping) { BallRef(world, joint).SetDamping(damping); }
void qphBallJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled) { BallRef(world, joint).SetCollisionEnabled(enabled); }
float qphBallJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetFreeDamping(); }
void qphBallJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping) { BallRef(world, joint).SetFreeDamping(damping); }
qphSwingShape qphBallJoint_GetSwingShape(const qphWorld* world, qphJointHandle joint) { return (qphSwingShape)BallRef(world, joint).GetSwingShape(); }
void qphBallJoint_SetSwingShape(qphWorld* world, qphJointHandle joint, qphSwingShape shape) { BallRef(world, joint).SetSwingShape((Quanta::BallJointDescription::SwingShape)shape); }
void qphBallJoint_SetSwingLimit(qphWorld* world, qphJointHandle joint, float halfAngle, float compliance, float restitution) { BallRef(world, joint).SetSwingLimit(halfAngle, compliance, restitution); }
void qphBallJoint_SetSwingLimits(qphWorld* world, qphJointHandle joint, float yMin, float yMax, float zMin, float zMax, float compliance, float restitution) { BallRef(world, joint).SetSwingLimits(yMin, yMax, zMin, zMax, compliance, restitution); }
void qphBallJoint_DisableSwingLimits(qphWorld* world, qphJointHandle joint) { BallRef(world, joint).DisableSwingLimits(); }
qphJointLimit qphBallJoint_GetMinSwingY(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMinSwingY()); }
void qphBallJoint_SetMinSwingY(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMinSwingY(ToCpp(limit)); }
qphJointLimit qphBallJoint_GetMaxSwingY(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMaxSwingY()); }
void qphBallJoint_SetMaxSwingY(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMaxSwingY(ToCpp(limit)); }
qphJointLimit qphBallJoint_GetMinSwingZ(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMinSwingZ()); }
void qphBallJoint_SetMinSwingZ(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMinSwingZ(ToCpp(limit)); }
qphJointLimit qphBallJoint_GetMaxSwingZ(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMaxSwingZ()); }
void qphBallJoint_SetMaxSwingZ(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMaxSwingZ(ToCpp(limit)); }
void qphBallJoint_SetTwistLimit(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution) { BallRef(world, joint).SetTwistLimit(min, max, compliance, restitution); }
void qphBallJoint_DisableTwistLimit(qphWorld* world, qphJointHandle joint) { BallRef(world, joint).DisableTwistLimit(); }
qphJointLimit qphBallJoint_GetMinTwist(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMinTwist()); }
void qphBallJoint_SetMinTwist(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMinTwist(ToCpp(limit)); }
qphJointLimit qphBallJoint_GetMaxTwist(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetMaxTwist()); }
void qphBallJoint_SetMaxTwist(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { BallRef(world, joint).SetMaxTwist(ToCpp(limit)); }
qphQuat qphBallJoint_GetRelativeRotation(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetRelativeRotation()); }
float qphBallJoint_GetTwistAngle(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetTwistAngle(); }
qphVec3 qphBallJoint_GetSwingAngles(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetSwingAngles()); }
float qphBallJoint_GetSwingAngle(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetSwingAngle(); }
qphVec3 qphBallJoint_GetRelativeAngularVelocity(const qphWorld* world, qphJointHandle joint) { return ToC(BallRef(world, joint).GetRelativeAngularVelocity()); }
float qphBallJoint_GetSeparation(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).GetSeparation(); }
bool qphBallJoint_IsAtSwingLimit(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).IsAtSwingLimit(); }
bool qphBallJoint_IsAtTwistLimit(const qphWorld* world, qphJointHandle joint) { return BallRef(world, joint).IsAtTwistLimit(); }

// Hinge joint
float qphHingeJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetBreakForce(); }
void qphHingeJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force) { HingeRef(world, joint).SetBreakForce(force); }
float qphHingeJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetBreakTorque(); }
void qphHingeJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque) { HingeRef(world, joint).SetBreakTorque(torque); }
qphVec3 qphHingeJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetReactionForce()); }
qphVec3 qphHingeJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetReactionTorque()); }
qphRigidbodyHandle qphHingeJoint_GetBody(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetBody()); }
qphRigidbodyHandle qphHingeJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetConnectedBody()); }
qphPose qphHingeJoint_GetAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetAnchor()); }
qphPose qphHingeJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetConnectedAnchor()); }
void qphHingeJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { HingeRef(world, joint).SetAnchor(ToCpp(anchor)); }
void qphHingeJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { HingeRef(world, joint).SetConnectedAnchor(ToCpp(anchor)); }
float qphHingeJoint_GetCompliance(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetCompliance(); }
void qphHingeJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance) { HingeRef(world, joint).SetCompliance(compliance); }
float qphHingeJoint_GetDamping(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetDamping(); }
void qphHingeJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping) { HingeRef(world, joint).SetDamping(damping); }
void qphHingeJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled) { HingeRef(world, joint).SetCollisionEnabled(enabled); }
float qphHingeJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetFreeDamping(); }
void qphHingeJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping) { HingeRef(world, joint).SetFreeDamping(damping); }
void qphHingeJoint_SetLimits(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution) { HingeRef(world, joint).SetLimits(min, max, compliance, restitution); }
void qphHingeJoint_DisableLimits(qphWorld* world, qphJointHandle joint) { HingeRef(world, joint).DisableLimits(); }
qphJointLimit qphHingeJoint_GetMinLimit(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetMinLimit()); }
void qphHingeJoint_SetMinLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { HingeRef(world, joint).SetMinLimit(ToCpp(limit)); }
qphJointLimit qphHingeJoint_GetMaxLimit(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetMaxLimit()); }
void qphHingeJoint_SetMaxLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { HingeRef(world, joint).SetMaxLimit(ToCpp(limit)); }
qphJointMotor qphHingeJoint_GetMotor(const qphWorld* world, qphJointHandle joint) { return ToC(HingeRef(world, joint).GetMotor()); }
void qphHingeJoint_SetMotor(qphWorld* world, qphJointHandle joint, qphJointMotor motor) { HingeRef(world, joint).SetMotor(ToCpp(motor)); }
void qphHingeJoint_SetMotorVelocity(qphWorld* world, qphJointHandle joint, float speed, float maxForce) { HingeRef(world, joint).SetMotorVelocity(speed, maxForce); }
void qphHingeJoint_SetMotorPosition(qphWorld* world, qphJointHandle joint, float target, float maxForce, float compliance) { HingeRef(world, joint).SetMotorPosition(target, maxForce, compliance); }
void qphHingeJoint_DisableMotor(qphWorld* world, qphJointHandle joint) { HingeRef(world, joint).DisableMotor(); }
bool qphHingeJoint_IsAtMinLimit(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).IsAtMinLimit(); }
bool qphHingeJoint_IsAtMaxLimit(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).IsAtMaxLimit(); }
float qphHingeJoint_GetAngle(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetAngle(); }
float qphHingeJoint_GetAngularVelocity(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetAngularVelocity(); }
float qphHingeJoint_GetSeparation(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetSeparation(); }
float qphHingeJoint_GetAxisMisalignment(const qphWorld* world, qphJointHandle joint) { return HingeRef(world, joint).GetAxisMisalignment(); }

// Slider joint
float qphSliderJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetBreakForce(); }
void qphSliderJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force) { SliderRef(world, joint).SetBreakForce(force); }
float qphSliderJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetBreakTorque(); }
void qphSliderJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque) { SliderRef(world, joint).SetBreakTorque(torque); }
qphVec3 qphSliderJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetReactionForce()); }
qphVec3 qphSliderJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetReactionTorque()); }
qphRigidbodyHandle qphSliderJoint_GetBody(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetBody()); }
qphRigidbodyHandle qphSliderJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetConnectedBody()); }
qphPose qphSliderJoint_GetAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetAnchor()); }
qphPose qphSliderJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetConnectedAnchor()); }
void qphSliderJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { SliderRef(world, joint).SetAnchor(ToCpp(anchor)); }
void qphSliderJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor) { SliderRef(world, joint).SetConnectedAnchor(ToCpp(anchor)); }
float qphSliderJoint_GetCompliance(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetCompliance(); }
void qphSliderJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance) { SliderRef(world, joint).SetCompliance(compliance); }
float qphSliderJoint_GetDamping(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetDamping(); }
void qphSliderJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping) { SliderRef(world, joint).SetDamping(damping); }
void qphSliderJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled) { SliderRef(world, joint).SetCollisionEnabled(enabled); }
float qphSliderJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetFreeDamping(); }
void qphSliderJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping) { SliderRef(world, joint).SetFreeDamping(damping); }
void qphSliderJoint_SetLimits(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution) { SliderRef(world, joint).SetLimits(min, max, compliance, restitution); }
void qphSliderJoint_DisableLimits(qphWorld* world, qphJointHandle joint) { SliderRef(world, joint).DisableLimits(); }
qphJointLimit qphSliderJoint_GetMinLimit(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetMinLimit()); }
void qphSliderJoint_SetMinLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { SliderRef(world, joint).SetMinLimit(ToCpp(limit)); }
qphJointLimit qphSliderJoint_GetMaxLimit(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetMaxLimit()); }
void qphSliderJoint_SetMaxLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit) { SliderRef(world, joint).SetMaxLimit(ToCpp(limit)); }
qphJointMotor qphSliderJoint_GetMotor(const qphWorld* world, qphJointHandle joint) { return ToC(SliderRef(world, joint).GetMotor()); }
void qphSliderJoint_SetMotor(qphWorld* world, qphJointHandle joint, qphJointMotor motor) { SliderRef(world, joint).SetMotor(ToCpp(motor)); }
void qphSliderJoint_SetMotorVelocity(qphWorld* world, qphJointHandle joint, float speed, float maxForce) { SliderRef(world, joint).SetMotorVelocity(speed, maxForce); }
void qphSliderJoint_SetMotorPosition(qphWorld* world, qphJointHandle joint, float target, float maxForce, float compliance) { SliderRef(world, joint).SetMotorPosition(target, maxForce, compliance); }
void qphSliderJoint_DisableMotor(qphWorld* world, qphJointHandle joint) { SliderRef(world, joint).DisableMotor(); }
bool qphSliderJoint_IsAtMinLimit(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).IsAtMinLimit(); }
bool qphSliderJoint_IsAtMaxLimit(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).IsAtMaxLimit(); }
float qphSliderJoint_GetPosition(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetPosition(); }
float qphSliderJoint_GetVelocity(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetVelocity(); }
float qphSliderJoint_GetSidewaysError(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetSidewaysError(); }
float qphSliderJoint_GetRotationError(const qphWorld* world, qphJointHandle joint) { return SliderRef(world, joint).GetRotationError(); }
