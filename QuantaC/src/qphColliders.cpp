#include "qphConvert.h"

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
