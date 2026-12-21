#include "qphConvert.h"

namespace
{
	// The C++ refs. Getters take a const world in C; the refs only read in them.
	Quanta::PhysicsWorld* World(const qphWorld* world) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world)); }
	Quanta::ForceFieldRef Ref(const qphWorld* world, qphForceFieldHandle field) { return World(world)->GetForceFieldRef(ToCpp(field)); }
}

qphFluidFlow qphFluidFlow_Air(qphVec3 velocity) { return ToC(Quanta::FluidFlow::Air(ToCpp(velocity))); }
qphFluidFlow qphFluidFlow_Water(qphVec3 velocity) { return ToC(Quanta::FluidFlow::Water(ToCpp(velocity))); }

void qphRigidbody_ApplyFluidForce(qphWorld* world, qphRigidbodyHandle body, const qphFluidFlow* flow, bool wake) { ToCpp(world)->GetRigidbodyRef(ToCpp(body)).ApplyFluidForce(ToCpp(*flow), wake); }
void qphSoftbody_ApplyFluidForce(qphWorld* world, qphSoftbodyHandle body, const qphFluidFlow* flow, bool wake) { ToCpp(world)->GetSoftbodyRef(ToCpp(body)).ApplyFluidForce(ToCpp(*flow), wake); }
void qphCollider_ApplyFluidForce(qphWorld* world, qphColliderHandle collider, const qphFluidFlow* flow, bool wake) { ToCpp(world)->GetColliderRef(ToCpp(collider)).ApplyFluidForce(ToCpp(*flow), wake); }

qphExplosion qphDefaultExplosion(void) { return ToC(Quanta::Explosion()); }
void qphWorld_Explode(qphWorld* world, const qphExplosion* explosion) { ToCpp(world)->Explode(ToCpp(*explosion)); }
void qphCollider_ApplyExplosion(qphWorld* world, qphColliderHandle collider, const qphExplosion* explosion) { ToCpp(world)->GetColliderRef(ToCpp(collider)).ApplyExplosion(ToCpp(*explosion)); }

qphForceFieldDescription qphDefaultForceFieldDescription(void) { return ToC(Quanta::ForceFieldDescription()); }

qphFieldEffect qphDefaultFieldEffect(qphFieldEffectType type)
{
	Quanta::FieldEffect effect;
	effect.type = (Quanta::FieldEffect::Type)type;
	return ToC(effect);
}

qphForceFieldHandle qphWorld_AddForceField(qphWorld* world, const qphForceFieldDescription* desc) { return ToC(ToCpp(world)->AddForceField(ToCpp(*desc))); }
bool qphWorld_ForceFieldExists(const qphWorld* world, qphForceFieldHandle field) { return ToCpp(world)->ForceFieldExists(ToCpp(field)); }
qphForceFieldDescription qphWorld_GetForceFieldDescription(const qphWorld* world, qphForceFieldHandle field) { return ToC(ToCpp(world)->GetForceFieldDescription(ToCpp(field))); }
void qphWorld_RemoveForceField(qphWorld* world, qphForceFieldHandle field) { ToCpp(world)->RemoveForceField(ToCpp(field)); }

void qphForceField_SetDescription(qphWorld* world, qphForceFieldHandle field, const qphForceFieldDescription* desc) { Ref(world, field).SetDescription(ToCpp(*desc)); }
qphPose qphForceField_GetPose(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetPose()); }
void qphForceField_SetPose(qphWorld* world, qphForceFieldHandle field, qphPose pose) { Ref(world, field).SetPose(ToCpp(pose)); }
qphVec3 qphForceField_GetPosition(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetPosition()); }
void qphForceField_SetPosition(qphWorld* world, qphForceFieldHandle field, qphVec3 position) { Ref(world, field).SetPosition(ToCpp(position)); }
qphQuat qphForceField_GetRotation(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetRotation()); }
void qphForceField_SetRotation(qphWorld* world, qphForceFieldHandle field, qphQuat rotation) { Ref(world, field).SetRotation(ToCpp(rotation)); }
qphFieldRegion qphForceField_GetRegion(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetRegion()); }
void qphForceField_SetRegion(qphWorld* world, qphForceFieldHandle field, const qphFieldRegion* region) { Ref(world, field).SetRegion(ToCpp(*region)); }
qphFieldEffect qphForceField_GetEffect(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetEffect()); }
void qphForceField_SetEffect(qphWorld* world, qphForceFieldHandle field, const qphFieldEffect* effect) { Ref(world, field).SetEffect(ToCpp(*effect)); }
qphFieldFalloff qphForceField_GetFalloff(const qphWorld* world, qphForceFieldHandle field) { return (qphFieldFalloff)Ref(world, field).GetFalloff(); }
void qphForceField_SetFalloff(qphWorld* world, qphForceFieldHandle field, qphFieldFalloff falloff) { Ref(world, field).SetFalloff((Quanta::FieldFalloff)falloff); }
qphLayerMask qphForceField_GetLayerMask(const qphWorld* world, qphForceFieldHandle field) { return ToC(Ref(world, field).GetLayerMask()); }
void qphForceField_SetLayerMask(qphWorld* world, qphForceFieldHandle field, qphLayerMask layerMask) { Ref(world, field).SetLayerMask(ToCpp(layerMask)); }
