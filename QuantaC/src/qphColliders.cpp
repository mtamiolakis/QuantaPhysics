#include "qphConvert.h"

namespace
{
	// The C++ ref of a collider. Getters take a const world in C; the ref only reads in them.
	Quanta::ColliderRef Ref(const qphWorld* world, qphColliderHandle collider) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world))->GetColliderRef(ToCpp(collider)); }
}

qphColliderDescription qphDefaultColliderDescription(void)
{
	qphColliderDescription desc = {};
	desc.rigidbody.value = QPH_INVALID_HANDLE;
	desc.softbody.value = QPH_INVALID_HANDLE;
	desc.pose.rotation.w = 1.0f;
	return desc;
}

qphColliderHandle qphWorld_AddCollider(qphWorld* world, const qphColliderDescription* desc) { return ToC(ToCpp(world)->AddCollider(ToCpp(*desc))); }
bool qphWorld_ColliderExists(const qphWorld* world, qphColliderHandle collider) { return ToCpp(world)->ColliderExists(ToCpp(collider)); }
void qphWorld_RemoveCollider(qphWorld* world, qphColliderHandle collider) { ToCpp(world)->RemoveCollider(ToCpp(collider)); }

void qphWorld_IgnoreCollision(qphWorld* world, qphColliderHandle a, qphColliderHandle b, bool ignore) { ToCpp(world)->IgnoreCollision(ToCpp(a), ToCpp(b), ignore); }

qphShapeHandle qphCollider_GetShape(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetShape()); }
void qphCollider_SetShape(qphWorld* world, qphColliderHandle collider, qphShapeHandle shape) { Ref(world, collider).SetShape(ToCpp(shape)); }
qphOwnerType qphCollider_GetOwnerType(const qphWorld* world, qphColliderHandle collider) { return (qphOwnerType)Ref(world, collider).GetOwnerType(); }
qphRigidbodyHandle qphCollider_GetRigidbody(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetRigidbody()); }
qphSoftbodyHandle qphCollider_GetSoftbody(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetSoftbody()); }
qphPose qphCollider_GetLocalPose(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetLocalPose()); }
void qphCollider_SetLocalPose(qphWorld* world, qphColliderHandle collider, qphPose pose) { Ref(world, collider).SetLocalPose(ToCpp(pose)); }
qphPose qphCollider_GetWorldPose(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetWorldPose()); }
qphBounds qphCollider_GetBounds(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetBounds()); }
int32_t qphCollider_GetLayer(const qphWorld* world, qphColliderHandle collider) { return Ref(world, collider).GetLayer(); }
void qphCollider_SetLayer(qphWorld* world, qphColliderHandle collider, int32_t layer) { Ref(world, collider).SetLayer(layer); }
bool qphCollider_IsTrigger(const qphWorld* world, qphColliderHandle collider) { return Ref(world, collider).IsTrigger(); }
void qphCollider_SetTrigger(qphWorld* world, qphColliderHandle collider, bool trigger) { Ref(world, collider).SetTrigger(trigger); }
bool qphCollider_AreContactEventsEnabled(const qphWorld* world, qphColliderHandle collider) { return Ref(world, collider).AreContactEventsEnabled(); }
void qphCollider_SetContactEventsEnabled(qphWorld* world, qphColliderHandle collider, bool enable) { Ref(world, collider).SetContactEventsEnabled(enable); }
qphSurfaceMaterialHandle qphCollider_GetSurfaceMaterial(const qphWorld* world, qphColliderHandle collider) { return ToC(Ref(world, collider).GetSurfaceMaterial()); }
void qphCollider_SetSurfaceMaterial(qphWorld* world, qphColliderHandle collider, qphSurfaceMaterialHandle material) { Ref(world, collider).SetSurfaceMaterial(ToCpp(material)); }
