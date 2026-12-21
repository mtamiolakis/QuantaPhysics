#include "qphConvert.h"

namespace
{
	// The C++ ref of a body. Getters take a const world in C; the ref only reads in them.
	Quanta::RigidbodyRef Ref(const qphWorld* world, qphRigidbodyHandle body) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world))->GetRigidbodyRef(ToCpp(body)); }
}

qphRigidbodyDescription qphDefaultRigidbodyDescription(void) { return ToC(Quanta::RigidbodyDescription()); }

qphRigidbodyHandle qphWorld_AddRigidbody(qphWorld* world, const qphRigidbodyDescription* desc, qphPose spawnPose) { return ToC(ToCpp(world)->AddRigidbody(ToCpp(*desc), ToCpp(spawnPose))); }
void qphWorld_RemoveRigidbody(qphWorld* world, qphRigidbodyHandle body) { ToCpp(world)->RemoveRigidbody(ToCpp(body)); }
bool qphWorld_RigidbodyExists(const qphWorld* world, qphRigidbodyHandle body) { return ToCpp(world)->RigidbodyExists(ToCpp(body)); }
int32_t qphWorld_GetRigidbodyCount(const qphWorld* world) { return ToCpp(world)->GetRigidbodyCount(); }

bool qphRigidbody_IsKinematic(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).IsKinematic(); }
void qphRigidbody_SetKinematic(qphWorld* world, qphRigidbodyHandle body, bool enabled) { Ref(world, body).SetKinematic(enabled); }
void qphRigidbody_MoveKinematic(qphWorld* world, qphRigidbodyHandle body, qphPose target, float dt) { Ref(world, body).MoveKinematic(ToCpp(target), dt); }

float qphRigidbody_GetMass(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetMass(); }
void qphRigidbody_SetMass(qphWorld* world, qphRigidbodyHandle body, float mass) { Ref(world, body).SetMass(mass); }
qphVec3 qphRigidbody_GetCenterOfMass(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetCenterOfMass()); }
qphVec3 qphRigidbody_GetWorldCenterOfMass(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetWorldCenterOfMass()); }
bool qphRigidbody_HasAutomaticCenterOfMass(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).HasAutomaticCenterOfMass(); }
void qphRigidbody_SetAutomaticCenterOfMass(qphWorld* world, qphRigidbodyHandle body, bool enabled) { Ref(world, body).SetAutomaticCenterOfMass(enabled); }
void qphRigidbody_SetCenterOfMass(qphWorld* world, qphRigidbodyHandle body, qphVec3 centerOfMass) { Ref(world, body).SetCenterOfMass(ToCpp(centerOfMass)); }
qphInertiaTensor qphRigidbody_GetInertiaTensor(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetInertiaTensor()); }
bool qphRigidbody_HasAutomaticInertiaTensor(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).HasAutomaticInertiaTensor(); }
void qphRigidbody_SetAutomaticInertiaTensor(qphWorld* world, qphRigidbodyHandle body, bool enabled) { Ref(world, body).SetAutomaticInertiaTensor(enabled); }
void qphRigidbody_SetInertiaTensor(qphWorld* world, qphRigidbodyHandle body, qphVec3 moments, qphQuat rotation) { Ref(world, body).SetInertiaTensor(ToCpp(moments), ToCpp(rotation)); }

qphCollisionDetectionMode qphRigidbody_GetCollisionDetectionMode(const qphWorld* world, qphRigidbodyHandle body) { return (qphCollisionDetectionMode)Ref(world, body).GetCollisionDetectionMode(); }
void qphRigidbody_SetCollisionDetectionMode(qphWorld* world, qphRigidbodyHandle body, qphCollisionDetectionMode mode) { Ref(world, body).SetCollisionDetectionMode((Quanta::CollisionDetectionMode)mode); }

qphPose qphRigidbody_GetPose(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetPose()); }
void qphRigidbody_SetPose(qphWorld* world, qphRigidbodyHandle body, qphPose pose) { Ref(world, body).SetPose(ToCpp(pose)); }
qphVec3 qphRigidbody_GetPosition(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetPosition()); }
void qphRigidbody_SetPosition(qphWorld* world, qphRigidbodyHandle body, qphVec3 position) { Ref(world, body).SetPosition(ToCpp(position)); }
qphQuat qphRigidbody_GetRotation(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetRotation()); }
void qphRigidbody_SetRotation(qphWorld* world, qphRigidbodyHandle body, qphQuat rotation) { Ref(world, body).SetRotation(ToCpp(rotation)); }
qphPose qphRigidbody_GetMassFramePose(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetMassFramePose()); }
void qphRigidbody_SetMassFramePose(qphWorld* world, qphRigidbodyHandle body, qphPose pose) { Ref(world, body).SetMassFramePose(ToCpp(pose)); }
qphVec3 qphRigidbody_GetMassFramePosition(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetMassFramePosition()); }
void qphRigidbody_SetMassFramePosition(qphWorld* world, qphRigidbodyHandle body, qphVec3 position) { Ref(world, body).SetMassFramePosition(ToCpp(position)); }
qphQuat qphRigidbody_GetMassFrameRotation(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetMassFrameRotation()); }
void qphRigidbody_SetMassFrameRotation(qphWorld* world, qphRigidbodyHandle body, qphQuat rotation) { Ref(world, body).SetMassFrameRotation(ToCpp(rotation)); }

qphVec3 qphRigidbody_GetLinearVelocity(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetLinearVelocity()); }
void qphRigidbody_SetLinearVelocity(qphWorld* world, qphRigidbodyHandle body, qphVec3 velocity) { Ref(world, body).SetLinearVelocity(ToCpp(velocity)); }
qphVec3 qphRigidbody_GetAngularVelocity(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetAngularVelocity()); }
void qphRigidbody_SetAngularVelocity(qphWorld* world, qphRigidbodyHandle body, qphVec3 angularVelocity) { Ref(world, body).SetAngularVelocity(ToCpp(angularVelocity)); }
qphVec3 qphRigidbody_GetPointVelocity(const qphWorld* world, qphRigidbodyHandle body, qphVec3 worldPoint) { return ToC(Ref(world, body).GetPointVelocity(ToCpp(worldPoint))); }
qphVec3 qphRigidbody_GetLocalPointVelocity(const qphWorld* world, qphRigidbodyHandle body, qphVec3 localPoint) { return ToC(Ref(world, body).GetLocalPointVelocity(ToCpp(localPoint))); }
float qphRigidbody_GetLinearDamping(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetLinearDamping(); }
void qphRigidbody_SetLinearDamping(qphWorld* world, qphRigidbodyHandle body, float damping) { Ref(world, body).SetLinearDamping(damping); }
float qphRigidbody_GetAngularDamping(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetAngularDamping(); }
void qphRigidbody_SetAngularDamping(qphWorld* world, qphRigidbodyHandle body, float damping) { Ref(world, body).SetAngularDamping(damping); }
float qphRigidbody_GetGravityScale(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetGravityScale(); }
void qphRigidbody_SetGravityScale(qphWorld* world, qphRigidbodyHandle body, float gravityScale) { Ref(world, body).SetGravityScale(gravityScale); }
qphMotionLocks qphRigidbody_GetMotionLocks(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetMotionLocks()); }
void qphRigidbody_SetMotionLocks(qphWorld* world, qphRigidbodyHandle body, qphMotionLocks locks) { Ref(world, body).SetMotionLocks(ToCpp(locks)); }

bool qphRigidbody_IsSleepCandidate(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).IsSleepCandidate(); }
bool qphRigidbody_IsSleeping(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).IsSleeping(); }
void qphRigidbody_WakeUp(qphWorld* world, qphRigidbodyHandle body) { Ref(world, body).WakeUp(); }
float qphRigidbody_GetSleepVelocityThreshold(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetSleepVelocityThreshold(); }
void qphRigidbody_SetSleepVelocityThreshold(qphWorld* world, qphRigidbodyHandle body, float threshold) { Ref(world, body).SetSleepVelocityThreshold(threshold); }
float qphRigidbody_GetSleepTime(const qphWorld* world, qphRigidbodyHandle body) { return Ref(world, body).GetSleepTime(); }
void qphRigidbody_SetSleepTime(qphWorld* world, qphRigidbodyHandle body, float sleepTime) { Ref(world, body).SetSleepTime(sleepTime); }

qphRigidbodyHandleSpan qphWorld_GetActiveRigidbodies(const qphWorld* world) { return ToC(ToCpp(world)->GetActiveRigidbodies()); }

void qphWorld_GetRigidbodyPoses(const qphWorld* world, const qphRigidbodyHandle* bodies, int32_t count, qphPose* outPoses)
{
	for (int32_t i = 0; i < count; i++)
		outPoses[i] = ToC(Ref(world, bodies[i]).GetPose());
}

void qphRigidbody_ApplyForce(qphWorld* world, qphRigidbodyHandle body, qphVec3 force, bool wake) { Ref(world, body).ApplyForce(ToCpp(force), wake); }
void qphRigidbody_ApplyForceAtPoint(qphWorld* world, qphRigidbodyHandle body, qphVec3 force, qphVec3 worldPoint, bool wake) { Ref(world, body).ApplyForceAtPoint(ToCpp(force), ToCpp(worldPoint), wake); }
void qphRigidbody_ApplyTorque(qphWorld* world, qphRigidbodyHandle body, qphVec3 torque, bool wake) { Ref(world, body).ApplyTorque(ToCpp(torque), wake); }
qphVec3 qphRigidbody_GetAppliedForce(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetAppliedForce()); }
qphVec3 qphRigidbody_GetAppliedTorque(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetAppliedTorque()); }
void qphRigidbody_ApplyLinearImpulse(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, bool wake) { Ref(world, body).ApplyLinearImpulse(ToCpp(impulse), wake); }
void qphRigidbody_ApplyAngularImpulse(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, bool wake) { Ref(world, body).ApplyAngularImpulse(ToCpp(impulse), wake); }
void qphRigidbody_ApplyImpulseAtPoint(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, qphVec3 worldPoint, bool wake) { Ref(world, body).ApplyImpulseAtPoint(ToCpp(impulse), ToCpp(worldPoint), wake); }

qphColliderHandleSpan qphRigidbody_GetAttachedColliders(const qphWorld* world, qphRigidbodyHandle body) { return ToC(Ref(world, body).GetAttachedColliders()); }
