#include "qphConvert.h"

namespace
{
	// The C++ ref of a constraint. Getters take a const world in C; the ref only reads in them.
	Quanta::SoftbodyRef Body(const qphWorld* world, qphSoftbodyHandle body) { return const_cast<Quanta::PhysicsWorld*>(ToCpp(world))->GetSoftbodyRef(ToCpp(body)); }
	Quanta::DistanceConstraintRef DistanceConstraintAt(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return Body(world, body).GetDistanceConstraintRef(constraint); }
	Quanta::TetrahedronVolumeConstraintRef TetrahedronVolumeConstraintAt(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return Body(world, body).GetTetrahedronVolumeConstraintRef(constraint); }
	Quanta::DihedralBendConstraintRef DihedralBendConstraintAt(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return Body(world, body).GetDihedralBendConstraintRef(constraint); }
	Quanta::SegmentBendConstraintRef SegmentBendConstraintAt(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return Body(world, body).GetSegmentBendConstraintRef(constraint); }
	Quanta::TetrahedronElasticityConstraintRef TetrahedronElasticityConstraintAt(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return Body(world, body).GetTetrahedronElasticityConstraintRef(constraint); }
}

// Distance constraint
int32_t qphDistanceConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DistanceConstraintAt(world, body, constraint).GetMaterialIndex(); }
void qphDistanceConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex) { DistanceConstraintAt(world, body, constraint).SetMaterial(materialIndex); }
int32_t qphDistanceConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DistanceConstraintAt(world, body, constraint).GetParticleAIndex(); }
int32_t qphDistanceConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DistanceConstraintAt(world, body, constraint).GetParticleBIndex(); }
float qphDistanceConstraint_GetRestDistance(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DistanceConstraintAt(world, body, constraint).GetRestDistance(); }
void qphDistanceConstraint_SetRestDistance(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restDistance) { DistanceConstraintAt(world, body, constraint).SetRestDistance(restDistance); }

// Tetrahedron volume constraint
int32_t qphTetrahedronVolumeConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetMaterialIndex(); }
void qphTetrahedronVolumeConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex) { TetrahedronVolumeConstraintAt(world, body, constraint).SetMaterial(materialIndex); }
int32_t qphTetrahedronVolumeConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetParticleAIndex(); }
int32_t qphTetrahedronVolumeConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetParticleBIndex(); }
int32_t qphTetrahedronVolumeConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetParticleCIndex(); }
int32_t qphTetrahedronVolumeConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetParticleDIndex(); }
float qphTetrahedronVolumeConstraint_GetRestVolume(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronVolumeConstraintAt(world, body, constraint).GetRestVolume(); }
void qphTetrahedronVolumeConstraint_SetRestVolume(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restVolume) { TetrahedronVolumeConstraintAt(world, body, constraint).SetRestVolume(restVolume); }

// Dihedral bend constraint
int32_t qphDihedralBendConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetMaterialIndex(); }
void qphDihedralBendConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex) { DihedralBendConstraintAt(world, body, constraint).SetMaterial(materialIndex); }
int32_t qphDihedralBendConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetParticleAIndex(); }
int32_t qphDihedralBendConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetParticleBIndex(); }
int32_t qphDihedralBendConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetParticleCIndex(); }
int32_t qphDihedralBendConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetParticleDIndex(); }
float qphDihedralBendConstraint_GetRestAngle(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return DihedralBendConstraintAt(world, body, constraint).GetRestAngle(); }
void qphDihedralBendConstraint_SetRestAngle(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restAngle) { DihedralBendConstraintAt(world, body, constraint).SetRestAngle(restAngle); }

// Segment bend constraint
int32_t qphSegmentBendConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return SegmentBendConstraintAt(world, body, constraint).GetMaterialIndex(); }
void qphSegmentBendConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex) { SegmentBendConstraintAt(world, body, constraint).SetMaterial(materialIndex); }
int32_t qphSegmentBendConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return SegmentBendConstraintAt(world, body, constraint).GetParticleAIndex(); }
int32_t qphSegmentBendConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return SegmentBendConstraintAt(world, body, constraint).GetParticleBIndex(); }
int32_t qphSegmentBendConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return SegmentBendConstraintAt(world, body, constraint).GetParticleCIndex(); }
float qphSegmentBendConstraint_GetRestHeight(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return SegmentBendConstraintAt(world, body, constraint).GetRestHeight(); }
void qphSegmentBendConstraint_SetRestHeight(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, float restHeight) { SegmentBendConstraintAt(world, body, constraint).SetRestHeight(restHeight); }

// Tetrahedron elasticity constraint
int32_t qphTetrahedronElasticityConstraint_GetMaterialIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetMaterialIndex(); }
void qphTetrahedronElasticityConstraint_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, int32_t materialIndex) { TetrahedronElasticityConstraintAt(world, body, constraint).SetMaterial(materialIndex); }
int32_t qphTetrahedronElasticityConstraint_GetParticleAIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetParticleAIndex(); }
int32_t qphTetrahedronElasticityConstraint_GetParticleBIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetParticleBIndex(); }
int32_t qphTetrahedronElasticityConstraint_GetParticleCIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetParticleCIndex(); }
int32_t qphTetrahedronElasticityConstraint_GetParticleDIndex(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetParticleDIndex(); }
float qphTetrahedronElasticityConstraint_GetRestVolume(const qphWorld* world, qphSoftbodyHandle body, int32_t constraint) { return TetrahedronElasticityConstraintAt(world, body, constraint).GetRestVolume(); }
void qphTetrahedronElasticityConstraint_SetRestShape(qphWorld* world, qphSoftbodyHandle body, int32_t constraint, qphVec3 a, qphVec3 b, qphVec3 c, qphVec3 d) { TetrahedronElasticityConstraintAt(world, body, constraint).SetRestShape(ToCpp(a), ToCpp(b), ToCpp(c), ToCpp(d)); }
