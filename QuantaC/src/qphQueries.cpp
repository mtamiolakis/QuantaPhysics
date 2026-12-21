#include "qphConvert.h"

bool qphWorld_Raycast(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit) { return ToCpp(world)->Raycast(ToCpp(ray), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
bool qphWorld_RaycastAny(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit) { return ToCpp(world)->RaycastAny(ToCpp(ray), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
int32_t qphWorld_RaycastAll(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHits, int32_t capacity) { return ToCpp(world)->RaycastAll(ToCpp(ray), ToCpp(layerMask), hitTriggers, ToCpp(outHits), capacity); }

bool qphWorld_Spherecast(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->Spherecast(ToCpp(*sphere), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
bool qphWorld_SpherecastAny(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->SpherecastAny(ToCpp(*sphere), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
int32_t qphWorld_SpherecastAll(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity) { return ToCpp(world)->SpherecastAll(ToCpp(*sphere), ToCpp(path), ToCpp(layerMask), hitTriggers, ToCpp(outHits), capacity); }
int32_t qphWorld_OverlapSphere(qphWorld* world, const qphSphereDescription* sphere, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity) { return ToCpp(world)->OverlapSphere(ToCpp(*sphere), ToCpp(worldPose), ToCpp(layerMask), hitTriggers, ToCpp(outColliders), capacity); }

bool qphWorld_Capsulecast(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->Capsulecast(ToCpp(*capsule), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
bool qphWorld_CapsulecastAny(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->CapsulecastAny(ToCpp(*capsule), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
int32_t qphWorld_CapsulecastAll(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity) { return ToCpp(world)->CapsulecastAll(ToCpp(*capsule), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, ToCpp(outHits), capacity); }
int32_t qphWorld_OverlapCapsule(qphWorld* world, const qphCapsuleDescription* capsule, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity) { return ToCpp(world)->OverlapCapsule(ToCpp(*capsule), ToCpp(worldPose), ToCpp(layerMask), hitTriggers, ToCpp(outColliders), capacity); }

bool qphWorld_Boxcast(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->Boxcast(ToCpp(*box), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
bool qphWorld_BoxcastAny(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit) { return ToCpp(world)->BoxcastAny(ToCpp(*box), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, *ToCpp(outHit)); }
int32_t qphWorld_BoxcastAll(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity) { return ToCpp(world)->BoxcastAll(ToCpp(*box), ToCpp(rotation), ToCpp(path), ToCpp(layerMask), hitTriggers, ToCpp(outHits), capacity); }
int32_t qphWorld_OverlapBox(qphWorld* world, const qphBoxDescription* box, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity) { return ToCpp(world)->OverlapBox(ToCpp(*box), ToCpp(worldPose), ToCpp(layerMask), hitTriggers, ToCpp(outColliders), capacity); }

qphShapeFeature qphRaycastResult_GetFeature(const qphRaycastResult* hit) { return (qphShapeFeature)ToCpp(hit)->GetFeature(); }
qphOwnerType qphRaycastResult_GetColliderOwnerType(const qphRaycastResult* hit) { return (qphOwnerType)ToCpp(hit)->GetColliderOwnerType(); }
qphRigidbodyHandle qphRaycastResult_GetRigidbody(const qphRaycastResult* hit) { return ToC(ToCpp(hit)->GetRigidbody()); }
qphSoftbodyHandle qphRaycastResult_GetSoftbody(const qphRaycastResult* hit) { return ToC(ToCpp(hit)->GetSoftbody()); }
int32_t qphRaycastResult_GetTriangleIndex(const qphRaycastResult* hit) { return ToCpp(hit)->GetTriangleIndex(); }
int32_t qphRaycastResult_GetShapeParticleIndex(const qphRaycastResult* hit) { return ToCpp(hit)->GetShapeParticleIndex(); }
int32_t qphRaycastResult_GetSegmentIndex(const qphRaycastResult* hit) { return ToCpp(hit)->GetSegmentIndex(); }
qphVec3 qphRaycastResult_GetBarycentric(const qphRaycastResult* hit) { return ToC(ToCpp(hit)->GetBarycentric()); }
qphVec3 qphRaycastResult_GetPointVelocity(const qphRaycastResult* hit) { return ToC(ToCpp(hit)->GetPointVelocity()); }
qphSurfaceMaterialHandle qphRaycastResult_GetSurfaceMaterial(const qphRaycastResult* hit) { return ToC(ToCpp(hit)->GetSurfaceMaterial()); }
bool qphRaycastResult_GetTriangle(const qphRaycastResult* hit, qphVec3* outA, qphVec3* outB, qphVec3* outC) { return ToCpp(hit)->GetTriangle(*ToCpp(outA), *ToCpp(outB), *ToCpp(outC)); }

qphShapeFeature qphShapecastResult_GetFeature(const qphShapecastResult* hit) { return (qphShapeFeature)ToCpp(hit)->GetFeature(); }
qphOwnerType qphShapecastResult_GetColliderOwnerType(const qphShapecastResult* hit) { return (qphOwnerType)ToCpp(hit)->GetColliderOwnerType(); }
qphRigidbodyHandle qphShapecastResult_GetRigidbody(const qphShapecastResult* hit) { return ToC(ToCpp(hit)->GetRigidbody()); }
qphSoftbodyHandle qphShapecastResult_GetSoftbody(const qphShapecastResult* hit) { return ToC(ToCpp(hit)->GetSoftbody()); }
int32_t qphShapecastResult_GetTriangleIndex(const qphShapecastResult* hit) { return ToCpp(hit)->GetTriangleIndex(); }
int32_t qphShapecastResult_GetShapeParticleIndex(const qphShapecastResult* hit) { return ToCpp(hit)->GetShapeParticleIndex(); }
int32_t qphShapecastResult_GetSegmentIndex(const qphShapecastResult* hit) { return ToCpp(hit)->GetSegmentIndex(); }
qphVec3 qphShapecastResult_GetBarycentric(const qphShapecastResult* hit) { return ToC(ToCpp(hit)->GetBarycentric()); }
qphVec3 qphShapecastResult_GetPointVelocity(const qphShapecastResult* hit) { return ToC(ToCpp(hit)->GetPointVelocity()); }
qphSurfaceMaterialHandle qphShapecastResult_GetSurfaceMaterial(const qphShapecastResult* hit) { return ToC(ToCpp(hit)->GetSurfaceMaterial()); }
bool qphShapecastResult_GetTriangle(const qphShapecastResult* hit, qphVec3* outA, qphVec3* outB, qphVec3* outC) { return ToCpp(hit)->GetTriangle(*ToCpp(outA), *ToCpp(outB), *ToCpp(outC)); }
